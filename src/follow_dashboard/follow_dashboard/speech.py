"""
speech.py — offline speech to text for the voice commands (Vosk).

The page records while the talk key is held and sends 16 kHz mono 16-bit
PCM; this turns it into text. The recogniser is limited to the command
vocabulary, which is what makes a small offline model reliable.

  pip3 install --user vosk
  model: https://alphacephei.com/vosk/models (vosk-model-small-en-us-0.15),
         unzipped to ~/.local/share/vosk/
"""
import json
import os
import threading

SAMPLE_RATE = 16000


class SpeechRecognizer:
    def __init__(self, model_path, vocabulary):
        self.model_path = os.path.expanduser(model_path)
        self.vocabulary = vocabulary
        self.model = None
        self.grammar = None
        self.status = 'not loaded'
        self.lock = threading.Lock()

    def load(self):
        """Load the model (a few seconds). Safe to call again; sets `status`."""
        with self.lock:
            if self.model is not None:
                return True
            self.status = 'loading'
            try:
                import vosk
            except ImportError:
                self.status = 'speech recognition is not installed (pip3 install --user vosk)'
                return False
            if not os.path.isdir(self.model_path):
                self.status = f'no speech model at {self.model_path} (see the README)'
                return False
            vosk.SetLogLevel(-1)
            self.model = vosk.Model(self.model_path)
            known = [w for w in self.vocabulary if self.model.vosk_model_find_word(w) >= 0]
            self.grammar = json.dumps(known + ['[unk]'])
            self.status = 'ready'
            return True

    def recognize(self, pcm):
        """Text for 16 kHz mono 16-bit little-endian PCM, '' if nothing was understood."""
        if not self.load():
            raise RuntimeError(self.status)
        import vosk
        rec = vosk.KaldiRecognizer(self.model, SAMPLE_RATE, self.grammar)
        rec.AcceptWaveform(pcm)
        text = json.loads(rec.FinalResult()).get('text', '')
        return ' '.join(w for w in text.split() if w != '[unk]')
