/**
 * @file key_flight.cpp
 * @brief Fly the drone from the laptop keyboard, like a commercial drone.
 *
 *   ros2 run follow_teleop key_flight
 *
 * Opens a small window. While it has the keyboard focus:
 *
 *   W / S        forward / back           Up / Down or R / F   climb / descend
 *   A / D        left / right             Left / Right or Q / E  turn
 *   Space        stop now (let go of the keys to fly again)
 *   - / =        slower / faster (1-10 m/s)
 *   T T          take off (press twice)   L L   land where it is (press twice)
 *   H            return home              G     go back to following the person
 *
 * Hold a key and the drone flies that way; let go and it brakes to a level
 * hover and holds there (mission_manager does the flying: /mission/stick).
 * Keys only count while held: the window losing focus, or this program
 * stopping, lets go of everything, and mission_manager brakes on its own when
 * the stick stream goes quiet.
 *
 * X11 gives real key press and release events (with detectable auto-repeat),
 * which a terminal cannot: it only repeats the key after a delay.
 *
 * Publications:  /mission/stick  geometry_msgs/Twist, 20 Hz, body frame (x forward, y left, z up)
 * Subscriptions: /mission/state  follow_msgs/MissionState
 * Clients:       /mission/manual (take off, follow), /mission/land, /mission/return
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>

#include <follow_msgs/msg/mission_state.hpp>
#include <follow_msgs/srv/manual_command.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "follow_teleop/keymap.hpp"

// X11 after ROS: its None/Bool/Status macros break rclcpp headers.
#include <X11/XKBlib.h>
#include <X11/Xft/Xft.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>

using namespace std::chrono_literals;
using follow_msgs::msg::MissionState;
using follow_msgs::srv::ManualCommand;
using std_srvs::srv::Trigger;

namespace {

constexpr int kWidth = 660, kHeight = 400;
constexpr double kConfirmWindow = 3.0;  // s between the two presses of T or L

double steady_now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class KeyFlight : public rclcpp::Node {
 public:
  KeyFlight() : Node("key_flight"), confirm_(kConfirmWindow) {
    speed_ = std::clamp(declare_parameter("speed_mps", 3.0), 1.0, 10.0);
    climb_ = declare_parameter("climb_mps", 2.0);
    yaw_rate_ = declare_parameter("yaw_rate_dps", 60.0) * M_PI / 180.0;
    stick_pub_ = create_publisher<geometry_msgs::msg::Twist>("/mission/stick", 10);
    state_sub_ = create_subscription<MissionState>("/mission/state", 10, [this](MissionState::SharedPtr m) {
      state_ = *m;
      state_rx_ = steady_now();
    });
    manual_cli_ = create_client<ManualCommand>("/mission/manual");
    land_cli_ = create_client<Trigger>("/mission/land");
    return_cli_ = create_client<Trigger>("/mission/return");
  }

  ~KeyFlight() override { close_window(); }

  // ------------------------------------------------------------- window
  bool open_window() {
    dpy_ = XOpenDisplay(nullptr);
    if (!dpy_) {
      RCLCPP_ERROR(get_logger(), "cannot open the X display (is DISPLAY set?)");
      return false;
    }
    const int scr = DefaultScreen(dpy_);
    visual_ = DefaultVisual(dpy_, scr);
    cmap_ = DefaultColormap(dpy_, scr);
    win_ = XCreateSimpleWindow(dpy_, RootWindow(dpy_, scr), 0, 0, kWidth, kHeight, 0, 0, 0);
    XStoreName(dpy_, win_, "Drone key flight");
    XSizeHints hints{};
    hints.flags = PMinSize | PMaxSize;
    hints.min_width = hints.max_width = kWidth;
    hints.min_height = hints.max_height = kHeight;
    XSetWMNormalHints(dpy_, win_, &hints);
    XSelectInput(dpy_, win_, KeyPressMask | KeyReleaseMask | FocusChangeMask | ExposureMask | StructureNotifyMask);
    wm_delete_ = XInternAtom(dpy_, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy_, win_, &wm_delete_, 1);
    // Held keys then send one press and one release, not a release/press per repeat.
    Bool supported = False;
    XkbSetDetectableAutoRepeat(dpy_, True, &supported);
    if (!supported)
      RCLCPP_WARN(get_logger(), "X server cannot hide key auto-repeat: flying may stutter while a key is held");

    buf_ = XCreatePixmap(dpy_, win_, kWidth, kHeight, DefaultDepth(dpy_, scr));
    gc_ = XCreateGC(dpy_, buf_, 0, nullptr);
    draw_ = XftDrawCreate(dpy_, buf_, visual_, cmap_);
    font_ = XftFontOpenName(dpy_, scr, "DejaVu Sans:size=11");
    bold_ = XftFontOpenName(dpy_, scr, "DejaVu Sans:bold:size=12");
    key_font_ = XftFontOpenName(dpy_, scr, "DejaVu Sans:bold:size=15");
    small_ = XftFontOpenName(dpy_, scr, "DejaVu Sans:size=9");
    XMapWindow(dpy_, win_);
    XFlush(dpy_);
    return true;
  }

  void close_window() {
    if (!dpy_) return;
    for (XftFont *f : {font_, bold_, key_font_, small_})
      if (f) XftFontClose(dpy_, f);
    for (auto &c : colors_) XftColorFree(dpy_, visual_, cmap_, &c.second);
    if (draw_) XftDrawDestroy(draw_);
    XFreeGC(dpy_, gc_);
    XFreePixmap(dpy_, buf_);
    XDestroyWindow(dpy_, win_);
    XCloseDisplay(dpy_);
    dpy_ = nullptr;
  }

  bool running() const { return running_; }

  void pump_events() {
    while (XPending(dpy_)) {
      XEvent ev;
      XNextEvent(dpy_, &ev);
      switch (ev.type) {
        case KeyPress:
          on_key(XLookupKeysym(&ev.xkey, 0), true);
          break;
        case KeyRelease:
          on_key(XLookupKeysym(&ev.xkey, 0), false);
          break;
        case FocusIn:
          focused_ = true;
          break;
        case FocusOut:
          focused_ = false;
          held_.clear();  // keys pressed elsewhere must not keep it flying
          break;
        case ClientMessage:
          if (Atom(ev.xclient.data.l[0]) == wm_delete_) running_ = false;
          break;
        default:
          break;
      }
    }
  }

  // --------------------------------------------------------------- keys
  void on_key(KeySym k, bool down) {
    if (k >= XK_A && k <= XK_Z) k += XK_a - XK_A;  // caps lock
    if (is_flying_key(k)) {
      if (down)
        held_.insert(k);
      else
        held_.erase(k);
      return;
    }
    if (!down) return;
    const double t = steady_now();
    switch (k) {
      case XK_space:
      case XK_Escape:
        held_.clear();
        confirm_.clear();
        say("stopped: let go of the keys, then press again to fly");
        break;
      case XK_minus:
      case XK_KP_Subtract:
        speed_ = std::max(1.0, speed_ - 1.0);
        break;
      case XK_equal:
      case XK_plus:
      case XK_KP_Add:
        speed_ = std::min(10.0, speed_ + 1.0);
        break;
      case XK_t:
        if (confirm_.press('t', t))
          manual(ManualCommand::Request::TAKEOFF, "take off");
        else
          say("press T again to take off");
        break;
      case XK_l:
        if (confirm_.press('l', t))
          trigger(land_cli_, "land");
        else
          say("press L again to land where it is");
        break;
      case XK_h:
        confirm_.clear();
        trigger(return_cli_, "return home");
        break;
      case XK_g:
        confirm_.clear();
        manual(ManualCommand::Request::FOLLOW, "follow the person");
        break;
      default:
        break;
    }
  }

  static bool is_flying_key(KeySym k) {
    switch (k) {
      case XK_w: case XK_s: case XK_a: case XK_d: case XK_q: case XK_e: case XK_r: case XK_f:
      case XK_Up: case XK_Down: case XK_Left: case XK_Right:
        return true;
      default:
        return false;
    }
  }

  void say(const std::string &s) {
    note_ = s;
    note_at_ = steady_now();
  }

  bool down(KeySym a, KeySym b = NoSymbol) const { return held_.count(a) || (b != NoSymbol && held_.count(b)); }

  follow_teleop::Held held() const {
    follow_teleop::Held h;
    h.forward = down(XK_w);
    h.back = down(XK_s);
    h.left = down(XK_a);
    h.right = down(XK_d);
    h.up = down(XK_Up, XK_r);
    h.down = down(XK_Down, XK_f);
    h.turn_left = down(XK_Left, XK_q);
    h.turn_right = down(XK_Right, XK_e);
    return h;
  }

  // ----------------------------------------------------------- commands
  void manual(uint8_t command, const std::string &what) {
    if (!manual_cli_->service_is_ready()) {
      say(what + ": mission manager is not running");
      return;
    }
    auto req = std::make_shared<ManualCommand::Request>();
    req->command = command;
    say(what + "...");
    manual_cli_->async_send_request(req, [this, what](rclcpp::Client<ManualCommand>::SharedFuture f) {
      say(what + ": " + f.get()->message);
    });
  }

  void trigger(const rclcpp::Client<Trigger>::SharedPtr &cli, const std::string &what) {
    if (!cli->service_is_ready()) {
      say(what + ": mission manager is not running");
      return;
    }
    say(what + "...");
    cli->async_send_request(std::make_shared<Trigger::Request>(),
                            [this, what](rclcpp::Client<Trigger>::SharedFuture f) {
                              say(what + ": " + f.get()->message);
                            });
  }

  /** 20 Hz: the stick stream, zero when nothing is held (mission_manager ignores zero). */
  void publish() {
    cmd_ = follow_teleop::stick_from_held(held(), speed_, climb_, yaw_rate_);
    geometry_msgs::msg::Twist m;
    m.linear.x = cmd_.forward;
    m.linear.y = cmd_.left;
    m.linear.z = cmd_.up;
    m.angular.z = cmd_.yaw_left;
    stick_pub_->publish(m);
  }

  void let_go() {
    held_.clear();
    publish();
  }

  // ------------------------------------------------------------ drawing
  XftColor &color(const char *name) {
    auto it = colors_.find(name);
    if (it == colors_.end()) {
      XftColor c;
      if (!XftColorAllocName(dpy_, visual_, cmap_, name, &c)) XftColorAllocName(dpy_, visual_, cmap_, "white", &c);
      it = colors_.emplace(name, c).first;
    }
    return it->second;
  }

  void fill(int x, int y, int w, int h, const char *c) {
    XSetForeground(dpy_, gc_, color(c).pixel);
    XFillRectangle(dpy_, buf_, gc_, x, y, w, h);
  }

  void text(XftFont *f, int x, int y, const std::string &s, const char *c) {
    if (f) XftDrawStringUtf8(draw_, &color(c), f, x, y, reinterpret_cast<const FcChar8 *>(s.data()), int(s.size()));
  }

  int text_width(XftFont *f, const std::string &s) {
    if (!f) return 0;
    XGlyphInfo g;
    XftTextExtentsUtf8(dpy_, f, reinterpret_cast<const FcChar8 *>(s.data()), int(s.size()), &g);
    return g.xOff;
  }

  void key(int x, int y, const std::string &label, bool on, const std::string &sub = "") {
    constexpr int s = 52;
    fill(x, y, s, s, on ? "#3fb27f" : "#2a3140");
    fill(x, y + s - 4, s, 4, on ? "#2b8a60" : "#1d2330");
    text(key_font_, x + (s - text_width(key_font_, label)) / 2, y + 32, label, on ? "#0b1410" : "#e6e9ef");
    if (!sub.empty()) text(small_, x + 4, y + 13, sub, on ? "#0b1410" : "#8a93a6");
  }

  void draw() {
    const double t = steady_now();
    const follow_teleop::Held h = held();
    fill(0, 0, kWidth, kHeight, "#141820");

    // Header: state of the drone.
    text(bold_, 20, 30, "Key flight", "#e6e9ef");
    std::string status = "no mission manager";
    const char *status_color = "#e0a040";
    if (t - state_rx_ < 2.0) {
      char buf[160];
      std::snprintf(buf, sizeof buf, "%s   alt %.1f m   heading %03.0f°", state_.state_name.c_str(),
                    -state_.setpoint_position[2], std::fmod(state_.setpoint_yaw * 180.0 / M_PI + 360.0, 360.0));
      status = buf;
      status_color = state_.state == MissionState::MANUAL ? "#e0c060" : "#9ad0ff";
      if (state_.state == MissionState::IDLE) {
        status = "IDLE: on the ground (T T to take off)";
        status_color = "#8a93a6";
      }
    }
    text(font_, kWidth - 20 - text_width(font_, status), 30, status, status_color);

    // Left: move keys (the right stick on a controller).
    const int lx = 40, ty = 70;
    key(lx, ty, "Q", h.turn_left, "turn");
    key(lx + 60, ty, "W", h.forward);
    key(lx + 120, ty, "E", h.turn_right, "turn");
    key(lx, ty + 60, "A", h.left);
    key(lx + 60, ty + 60, "S", h.back);
    key(lx + 120, ty + 60, "D", h.right);
    text(small_, lx, ty + 132, "W S A D: move     Q E: turn", "#8a93a6");

    // Middle: R / F.
    const int mx = 270;
    key(mx, ty, "R", h.up, "up");
    key(mx, ty + 60, "F", h.down, "down");

    // Right: arrows (the left stick: height and turn).
    const int rx = 420;
    key(rx + 60, ty, "↑", h.up);
    key(rx, ty + 60, "←", h.turn_left);
    key(rx + 60, ty + 60, "↓", h.down);
    key(rx + 120, ty + 60, "→", h.turn_right);
    text(small_, rx, ty + 132, "↑ ↓: climb / descend    ← →: turn", "#8a93a6");

    // Speed and live command.
    char buf[200];
    std::snprintf(buf, sizeof buf, "Speed %.0f m/s   ( - slower   = faster )", speed_);
    text(font_, 40, 245, buf, "#e6e9ef");
    std::snprintf(buf, sizeof buf, "command  fwd %+.1f   left %+.1f   up %+.1f m/s   turn %+.0f°/s", cmd_.forward,
                  cmd_.left, cmd_.up, cmd_.yaw_left * 180.0 / M_PI);
    text(small_, 40, 266, buf, "#8a93a6");

    // Commands, with the one waiting for its second press lit.
    const char pend = confirm_.pending(t);
    int x = 40;
    for (const auto &[label, k] : {std::pair<std::string, char>{"T T take off", 't'}, {"L L land", 'l'},
                                   {"H home", 'h'}, {"G follow person", 'g'}, {"Space stop", ' '}}) {
      const int w = text_width(font_, label) + 16;
      fill(x, 284, w, 26, pend == k ? "#e0a040" : "#232a37");
      text(font_, x + 8, 302, label, pend == k ? "#141820" : "#c8cdd8");
      x += w + 8;
    }

    // Last reply, or what the mission manager says.
    std::string msg = t - note_at_ < 5.0 ? note_ : "";
    if (msg.empty() && t - state_rx_ < 2.0) msg = state_.message;
    text(font_, 40, 336, msg, "#c8cdd8");

    // Focus: keys only fly while this window has them.
    if (focused_) {
      fill(0, kHeight - 34, kWidth, 34, "#183526");
      text(font_, 20, kHeight - 12, "Keys active: hold to fly, let go to stop and hover", "#7fe0aa");
    } else {
      fill(0, kHeight - 34, kWidth, 34, "#3a2a14");
      text(font_, 20, kHeight - 12, "Click this window to fly with the keys", "#f0c070");
    }

    XCopyArea(dpy_, buf_, win_, gc_, 0, 0, kWidth, kHeight, 0, 0);
    XFlush(dpy_);
  }

 private:
  Display *dpy_{nullptr};
  Visual *visual_{nullptr};
  Colormap cmap_{};
  Window win_{};
  Pixmap buf_{};
  GC gc_{};
  XftDraw *draw_{nullptr};
  XftFont *font_{nullptr}, *bold_{nullptr}, *key_font_{nullptr}, *small_{nullptr};
  std::map<std::string, XftColor> colors_;
  Atom wm_delete_{};
  bool running_{true}, focused_{false};

  std::set<KeySym> held_;
  follow_teleop::DoublePress confirm_;
  follow_teleop::StickCmd cmd_{};
  double speed_, climb_, yaw_rate_;
  std::string note_;
  double note_at_{-1e9};
  MissionState state_;
  double state_rx_{-1e9};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stick_pub_;
  rclcpp::Subscription<MissionState>::SharedPtr state_sub_;
  rclcpp::Client<ManualCommand>::SharedPtr manual_cli_;
  rclcpp::Client<Trigger>::SharedPtr land_cli_, return_cli_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<KeyFlight>();
  if (!node->open_window()) {
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  auto next = std::chrono::steady_clock::now();
  while (rclcpp::ok() && node->running()) {
    node->pump_events();
    exec.spin_some(0ms);
    if (std::chrono::steady_clock::now() >= next) {
      node->publish();
      node->draw();
      next += 50ms;
    }
    std::this_thread::sleep_for(5ms);
  }
  node->let_go();  // a last zero; mission_manager would also brake on its own after stick_timeout_s
  node->close_window();
  rclcpp::shutdown();
  return 0;
}
