# -*- coding: utf-8 -*-
"""
语音播报（Windows 自带 System.Speech，无需额外安装依赖）
==========================================================
通过一个常驻 PowerShell 进程调用 SpeechSynthesizer：
    - 启动时优先选择 zh-CN 中文语音（如 Microsoft Huihui Desktop）；
    - Python 端把文本 base64(UTF-8) 后写入 stdin（纯 ASCII，避免代码页问题）；
    - PowerShell 同步朗读完后回一行 "SPOKEN"，speak() 才返回，
      保证"说完后开始计时"的时序。

用法：
    sp = Speaker()
    sp.speak("请准备，将手轻放在假人上")   # 阻塞到说完
    sp.close()

没有 PowerShell / 无中文语音时 speak() 返回 False，调用方应继续静默流程。
"""

import base64
import queue
import subprocess
import threading

_PS_SCRIPT = r"""
Add-Type -AssemblyName System.Speech
$s = New-Object System.Speech.Synthesis.SpeechSynthesizer
foreach ($v in $s.GetInstalledVoices()) {
    if ($v.VoiceInfo.Culture.Name -eq 'zh-CN') {
        $s.SelectVoice($v.VoiceInfo.Name)
        break
    }
}
$s.Rate = 0
$s.Volume = 100
[Console]::Out.WriteLine("READY")
[Console]::Out.Flush()
while ($true) {
    $line = [Console]::In.ReadLine()
    if ($line -eq $null) { break }
    $line = $line.Trim()
    if ($line -eq "QUIT") { break }
    if ($line -eq "") { continue }
    try {
        $text = [Text.Encoding]::UTF8.GetString([Convert]::FromBase64String($line))
        $s.Speak($text)
    } catch {}
    [Console]::Out.WriteLine("SPOKEN")
    [Console]::Out.Flush()
}
"""


class Speaker(object):
    """常驻 PowerShell TTS；speak() 阻塞到朗读完成。线程安全。"""

    def __init__(self):
        self._proc = None
        self._lock = threading.Lock()
        self._q = queue.Queue()
        self.available = True      # 连续失败后置 False，不再尝试

    # ------------------------------------------------------------------
    def _read_loop(self, proc):
        try:
            for raw in proc.stdout:
                self._q.put(raw.decode("utf-8", "replace").strip())
        except Exception:
            pass
        self._q.put("__EOF__")

    def _start(self):
        encoded = base64.b64encode(_PS_SCRIPT.encode("utf-16-le")).decode("ascii")
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        proc = subprocess.Popen(
            ["powershell", "-NoProfile", "-NonInteractive",
             "-EncodedCommand", encoded],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, creationflags=flags)
        self._proc = proc
        threading.Thread(target=self._read_loop, args=(proc,), daemon=True).start()
        # 等 READY（丢掉可能残留的旧消息）
        try:
            while True:
                msg = self._q.get(timeout=15)
                if msg == "READY":
                    return
                if msg == "__EOF__":
                    raise RuntimeError("TTS 进程提前退出")
        except queue.Empty:
            self._kill()
            raise RuntimeError("TTS 初始化超时")

    def _kill(self):
        proc, self._proc = self._proc, None
        if proc is not None:
            try:
                proc.kill()
            except Exception:
                pass

    def warmup(self):
        """后台预启动（省掉第一次播报时的进程启动延迟）"""
        with self._lock:
            if self.available and (self._proc is None or self._proc.poll() is not None):
                try:
                    self._start()
                except Exception:
                    self.available = False

    # ------------------------------------------------------------------
    def speak(self, text, timeout=25.0):
        """同步朗读一句话；说完返回 True。失败/超时返回 False（不抛异常）。"""
        with self._lock:
            if not self.available:
                return False
            if self._proc is None or self._proc.poll() is not None:
                try:
                    self._start()
                except Exception:
                    self.available = False
                    return False
            payload = base64.b64encode(text.encode("utf-8")).decode("ascii")
            try:
                self._proc.stdin.write((payload + "\n").encode("ascii"))
                self._proc.stdin.flush()
            except Exception:
                self._kill()
                self.available = False
                return False
            try:
                while True:
                    msg = self._q.get(timeout=timeout)
                    if msg == "SPOKEN":
                        return True
                    if msg == "__EOF__":
                        self._kill()
                        return False
            except queue.Empty:
                self._kill()
                return False

    def close(self):
        with self._lock:
            proc = self._proc
            if proc is not None and proc.poll() is None:
                try:
                    proc.stdin.write(b"QUIT\n")
                    proc.stdin.flush()
                except Exception:
                    pass
                try:
                    proc.wait(timeout=2)
                except Exception:
                    pass
            self._kill()


if __name__ == "__main__":
    sp = Speaker()
    ok = sp.speak("语音播报测试正常")
    print("speak ok:", ok)
    sp.close()
