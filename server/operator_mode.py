"""Operator-driven mission: a person drives the robot, the HRI engine tells them what to do.

The encounter engine (encounter.py) runs exactly as in the autonomous mission, but its answer is turned
into a command for the operator instead of driving the wheels:
  DRIVE           -> "go"    İLERLE
  ("hold", msg)   -> "stop"  DUR
  ("slow", msg)   -> "slow"  YAVAŞ İLERLE
  ("pause", msg)  -> "stop"  DUR (encounter took too long)
In the yield (good) and go (bad) phases the operator must also flash the selector: blue (B) or red (R).
With lock_forward on, the server refuses forward wheel commands while the command is "stop" and caps the
speed while it is "slow", so a scored encounter is not spoiled by the robot rolling into the person.
No ROS here: the engine, the clock and "is a page still watching" come through callables (testable).
"""

import threading
import time

CMD_TEXT = {"go": "İLERLE", "stop": "DUR", "slow": "YAVAŞ İLERLE"}


class OperatorMission:
    def __init__(self, get_engine, client_alive=None, get_slow_cap=None, clock=time.monotonic):
        self._get_engine = get_engine        # -> EncounterManager or None
        self._client_alive = client_alive    # -> bool: a page polled /status recently
        self._get_slow_cap = get_slow_cap    # -> max wheel speed while "slow"
        self._clock = clock
        self.lock = threading.Lock()
        self.active = False
        self.lock_forward = True
        self.t_start = None
        self.view = self._idle_view("Operatör modu kapalı.")

    @staticmethod
    def _idle_view(text):
        return {"cmd": "stop", "cmd_text": "--", "title": "Operatör modu kapalı", "text": text,
                "need_led": None, "state": "idle", "person": None, "verdict": None}

    def start(self, lock_forward=True):
        with self.lock:
            self.active = True
            self.lock_forward = bool(lock_forward)
            self.t_start = self._clock()
            self.view = {"cmd": "go", "cmd_text": CMD_TEXT["go"], "title": "Yol boş",
                         "text": "İlerle. Önüne biri çıkınca ne yapacağın burada yazacak.",
                         "need_led": None, "state": "idle", "person": None, "verdict": None}

    def stop(self, why="Operatör modu kapatıldı."):
        with self.lock:
            self.active = False
            self.view = self._idle_view(why)

    def set_lock(self, on):
        with self.lock:
            self.lock_forward = bool(on)

    def tick(self):
        """Called ~10x a second: run the encounter engine and turn its answer into a command."""
        with self.lock:
            if not self.active:
                return
        if self._client_alive is not None and not self._client_alive():
            self.stop("Sayfa cevap vermiyor: operatör modu kapandı.")
            return
        eng = self._get_engine()
        if eng is None:
            with self.lock:
                self.view = {"cmd": "go", "cmd_text": CMD_TEXT["go"], "title": "Yüz tanıma kapalı",
                             "text": "HRI motoru çalışmıyor: komut verilemez, dikkatli sür.",
                             "need_led": None, "state": "off", "person": None, "verdict": None}
            return
        kind, msg = eng.gate()
        b = eng.brief()
        view = self._command(kind, msg, b)
        with self.lock:
            if self.active:
                self.view = view

    def _command(self, kind, msg, b):
        st = b.get("state", "idle")
        enc = b.get("encounter") or {}
        person = enc.get("person") or b.get("person")
        verdict = enc.get("verdict")
        who = person or "Kişi"
        cmd = {"drive": "go", "hold": "stop", "slow": "slow", "pause": "stop"}.get(kind, "stop")
        need = None
        if not b.get("enabled", True):
            title, text = "Görev HRI kapalı", "Yüz için durma kuralı kapalı: serbest sürüş."
        elif kind == "pause":
            title, text = "DUR · karşılaşma çok uzadı", msg or "Bekle; yol açılınca ilerle."
        elif st == "stop":
            if enc.get("stages", {}).get("identified") is None:
                title = "Yeni insan tespit edildi · DUR" if not person else f"{person} tespit edildi · DUR"
                text = "Yüz tanınıyor... Kıpırdama, robotu durdur."
            else:
                title, text = f"{who} · analiz ediliyor", "Dur ve bekle."
        elif st == "observe":
            title, text = f"{who} · BELİRSİZ: gözleniyor", "Dur, kıpırdama: kişi yol verecek mi? (sistem izliyor)"
        elif st == "yield_good":
            need = "blue_flash"
            title, text = f"{who} İYİ İNSAN · YOL VER", "Mavi selektör at (B) ve dur; kişinin geçmesini bekle."
        elif st == "let_pass":
            title, text = f"{who} geçiyor · bekle", "Kişi yol vermedi / geçiyor: dur, geçmesine izin ver."
        elif st == "pass":
            title, text = "Kişi yol verdi · geçebilirsin", "Yavaşça ilerle."
        elif st == "go":
            need = "red_flash"
            title, text = f"{who} KÖTÜ İNSAN · YOL VERME", "Kırmızı selektör at (R) ve yavaşça, yol vermeden geç."
        elif enc:
            title, text = "Yol açık", "İlerle."
        else:
            title, text = "Yol boş", "İlerle. Önüne biri çıkınca ne yapacağın burada yazacak."
        return {"cmd": cmd, "cmd_text": CMD_TEXT[cmd], "title": title, "text": text, "need_led": need,
                "state": st, "person": person, "verdict": verdict}

    def filter_wheels(self, left, right):
        """With lock_forward: no forward motion on "stop", capped speed on "slow". -> (left, right, blocked)."""
        with self.lock:
            if not (self.active and self.lock_forward):
                return left, right, None
            cmd = self.view.get("cmd")
        if cmd == "stop" and (left + right) > 0:
            return 0.0, 0.0, "DUR komutu: ileri sürüş kilitli."
        if cmd == "slow" and self._get_slow_cap is not None:
            cap = float(self._get_slow_cap())
            m = max(abs(left), abs(right))
            if m > cap > 0:
                k = cap / m
                return left * k, right * k, "YAVAŞ komutu: hız sınırlandı."
        return left, right, None

    def status(self):
        with self.lock:
            out = dict(self.view)
            out["active"] = self.active
            out["lock_forward"] = self.lock_forward
            out["since_s"] = round(self._clock() - self.t_start, 1) if (self.active and self.t_start) else None
            return out
