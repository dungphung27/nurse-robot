#!/usr/bin/env python3
"""Microphone -> Silero VAD -> ZipFormer -> Ollama streaming -> TinyVoca.
V3 Navigation: retains V2.3 audio pipeline; optional system-Python ROS worker.
Use --navigation --nav-execute --nav-allow-unverified ONLY for supervised Gazebo.
Without --navigation, original conversation / AEC / barge-in modes remain available.
"""
import argparse
from collections import deque
import json
import http.client
import select
import socket
from urllib.parse import urlsplit
import os
import wave
from contextlib import nullcontext
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
import unicodedata
from pathlib import Path

SR = 24000
END = object()
SYSTEM = (
    'Bạn là trợ lý hội thoại của robot hỗ trợ y tá. Luôn nói tiếng Việt tự nhiên, '
    'xưng em, gọi người dùng là anh, dùng dạ, nha, nè khi phù hợp. '
    'Trả lời ngắn gọn bằng một đến ba câu, dùng dấu câu tự nhiên. '
    'Chỉ trả lời văn bản thuần để đọc thành tiếng, không Markdown, không emoji hay biểu tượng cảm xúc. '
    'Đây là phiên bản thử nghiệm hội thoại, chưa có công cụ điều khiển robot. '
    'Không khẳng định đã đi đến đâu, đã kiểm tra bệnh nhân hay đã thực hiện '
    'hành động thực tế, kể cả khi lịch sử hội thoại nói khác. Nếu được yêu cầu hành động, xác nhận yêu cầu và nói '
    'rõ hiện chưa kết nối chức năng đó. Không tự suy đoán thông tin bệnh nhân.'
)
BOUNDARY = re.compile(r'''[,.!?;:…]+["'”’»)]*(?=\s|$)''')
ABBREV = re.compile(r'(?i)(?:\b(?:bs|ths|ts|pgs|tp|mr|mrs|dr|ms|st|vs|v\.v|vd|e\.g|i\.e)|\b[A-Z])\.$')

def clean_tts_text(text):
    """Remove nonspoken pictographs/formatting without stripping Vietnamese accents.

    Keep ordinary punctuation, digits, currency, degree and math symbols for G2P.
    This is a TTS-only filter: raw LLM output is still retained in chat history.
    """
    text = unicodedata.normalize('NFC', text)
    # Remove keycap emoji as a unit, rather than pronouncing their digit.
    text = re.sub(r'[0-9#*]\ufe0f?\u20e3', ' ', text)
    text = ''.join(
        ' ' if (unicodedata.category(c) == 'So' and c not in '°℃℉')
        else '' if (unicodedata.category(c) == 'Cf' or c in '\ufe0e\ufe0f')
        else c
        for c in text
    )
    # Markdown emphasis/code fences are not spoken.
    text = re.sub(r'[`*_]+', '', text)
    return re.sub(r'\s+', ' ', text).strip()


def has_speech(text):
    return any(c.isalnum() for c in text)


class Segmenter:
    def __init__(self):
        self.buffer = ''
    def feed(self, delta='', final=False):
        self.buffer += delta
        parts, start = [], 0
        for m in BOUNDARY.finditer(self.buffer):
            if m.end() == len(self.buffer) and not final:
                break
            text = clean_tts_text(self.buffer[start:m.end()])
            if not has_speech(text):
                continue
            if m.group().startswith('.') and ABBREV.search(text):
                continue
            # Keep a short opening such as 'Dạ,' with the following phrase;
            # TinyVoca handles internal punctuation with its own pause input.
            if m.group().startswith(',') and len(text.split()) < 4:
                continue
            parts.append(text)
            start = m.end()
        self.buffer = self.buffer[start:]
        if final:
            tail = clean_tts_text(self.buffer)
            if has_speech(tail):
                parts.append(tail)
            self.buffer = ''
        return parts

def pause_ms(text, args):
    tail = text.rstrip(' \t\n"\'”’»)')
    if tail.endswith(('.', '!', '?', '…')):
        return args.period_ms
    if tail.endswith((';', ':')):
        return args.semicolon_ms
    if tail.endswith(','):
        return args.comma_ms
    return 0

def min_pause(audio, ms, np):
    target = round(SR * ms / 1000)
    if target <= 0:
        return audio
    tail = audio[-target:]
    voiced = np.flatnonzero(np.abs(tail) > .005)
    quiet = len(tail) if not len(voiced) else len(tail)-1-int(voiced[-1])
    return np.pad(audio, (0, max(0, target-quiet)))

def ollama_stream(args, messages, stop):
    options = {'num_ctx': args.num_ctx, 'num_predict': args.num_predict,
               'temperature': args.temperature}
    if args.llm_threads is not None:
        options['num_thread'] = args.llm_threads
    body = {'model': args.model, 'messages': messages, 'stream': True,
            'keep_alive': '10m', 'options': options}
    url = urlsplit(args.url.rstrip('/') + '/api/chat')
    if url.scheme not in ('http', 'https') or not url.hostname:
        raise ValueError('Ollama URL must use http or https')
    cls = http.client.HTTPSConnection if url.scheme == 'https' else http.client.HTTPConnection
    conn = cls(url.hostname, url.port, timeout=120)
    finished = threading.Event()
    watcher = None
    try:
        conn.connect()
        sock = conn.sock
        def cancel_socket():
            while not finished.is_set():
                if stop.wait(.02):
                    try:
                        sock.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass
                    return
        watcher = threading.Thread(target=cancel_socket, daemon=True)
        watcher.start()
        if stop.is_set():
            return
        conn.request('POST', url.path, body=json.dumps(body).encode('utf-8'),
                     headers={'Content-Type':'application/json'})
        with conn.getresponse() as response:
            if response.status != 200:
                raise RuntimeError(f'Ollama HTTP {response.status}: {response.read().decode(errors="replace")}')
            for line in response:
                if stop.is_set():
                    return
                if not line.strip():
                    continue
                event = json.loads(line)
                if event.get('error'):
                    raise RuntimeError(event['error'])
                yield event
                if event.get('done'):
                    return
        if not stop.is_set():
            raise RuntimeError('Ollama stream ended without done=true')
    except Exception:
        if not stop.is_set():
            raise
    finally:
        finished.set()
        conn.close()
        if watcher is not None:
            watcher.join(timeout=.2)


def metrics(event):
    def ms(name):
        return event.get(name, 0)/1e6
    count = event.get('eval_count', 0)
    elapsed = event.get('eval_duration', 0)/1e9
    print(f'\nLLM load: {ms("load_duration"):.1f} ms | '
          f'Prompt eval: {ms("prompt_eval_duration"):.1f} ms | '
          f'LLM total: {ms("total_duration"):.1f} ms')
    print(f'Generated tokens: {count} | Speed: {count/elapsed if elapsed else 0:.2f} token/s | '
          f'Done reason: {event.get("done_reason", "unknown")}')

def load_tts(args):
    import numpy as np
    import onnxruntime as ort
    import sounddevice as sd
    # TinyVoca source and its exact model are imported into the Nurse Robot repo.
    root = Path(args.tinyvoca_root).expanduser().resolve()
    src = root/'src'
    model = Path(args.tts_model).expanduser().resolve() if args.tts_model else root/'models/tiny-voca-v0.2.2.onnx'
    if not src.is_dir():
        raise FileNotFoundError(f'Thiếu thư mục mã nguồn TinyVoca: {src}; dùng --tinyvoca-root')
    if not model.is_file():
        raise FileNotFoundError(f'Thiếu model TinyVoca: {model}; dùng --tts-model')
    sys.path.insert(0, str(src))
    from tiny_voca_vi.g2p import phonemize, stress_features
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = args.threads
    opts.inter_op_num_threads = 1
    opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    opts.add_session_config_entry('session.intra_op.allow_spinning', '0')
    opts.add_session_config_entry('session.inter_op.allow_spinning', '0')
    t = time.perf_counter()
    session = ort.InferenceSession(str(model),
                                   sess_options=opts, providers=['CPUExecutionProvider'])
    print(f'TTS model load: {(time.perf_counter()-t)*1000:.1f} ms')
    def synthesize(text):
        text = clean_tts_text(text)
        if not has_speech(text):
            return np.empty(0, dtype=np.float32)
        utt = phonemize(text)
        # A valid-looking string can still produce zero phonemes. Never pass
        # an empty sequence into the ONNX attention/reshape operators.
        if len(utt.phoneme_ids) == 0:
            return np.empty(0, dtype=np.float32)
        inputs = {
            'phoneme_ids': np.array([utt.phoneme_ids], dtype=np.int64),
            'tone_ids': np.array([utt.tone_ids], dtype=np.int64),
            'syl_pos': np.array([utt.syl_pos], dtype=np.int64),
            'voice_id': np.array([args.voice], dtype=np.int64),
            'speed': np.array([args.speed], dtype=np.float32),
            'pitch_shift': np.array([0.0], dtype=np.float32),
            'pause': np.array([args.model_pause], dtype=np.float32),
            'stress': np.array([stress_features(utt)], dtype=np.float32),
        }
        audio = session.run(['audio'], inputs)[0].reshape(-1)
        return np.ascontiguousarray(np.clip(audio, -1, 1), dtype=np.float32)
    synthesize('Xin chào.')
    return np, sd, synthesize


class PCMBuffer:
    """Single producer/consumer deque for CPython; callback never waits for TTS.

    PCM arrays are published whole and never mutated. PortAudio pulls variable
    blocks. Missing data is silence; END drains the final buffer before stopping.
    """
    def __init__(self, sd):
        self.sd = sd
        self.pending = deque()
        self.events = deque()
        self.current = None
        self.offset = 0
        self.finished = False
        self.first = False
        self.underruns = 0
        self.gap_frames = 0

    def callback(self, outdata, frames, timing, status):
        outdata.fill(0)
        if status.output_underflow:
            self.underruns += 1
        pos = 0
        while pos < frames:
            if self.current is None:
                if self.finished:
                    raise self.sd.CallbackStop
                try:
                    item = self.pending.popleft()
                except IndexError:
                    self.gap_frames += frames - pos
                    return
                if item is END:
                    self.finished = True
                    raise self.sd.CallbackStop
                chunk, self.current = item
                self.offset = 0
                if not self.first:
                    self.first = True
                    self.events.append((time.perf_counter(), 'first', chunk))
                self.events.append((time.perf_counter(), 'play', chunk))
            count = min(frames-pos, len(self.current)-self.offset)
            outdata[pos:pos+count, 0] = self.current[self.offset:self.offset+count]
            pos += count
            self.offset += count
            if self.offset == len(self.current):
                self.current = None


def play_portaudio(args, sd, audio_q, log):
    """Open output only when first PCM exists. Drain on successful completion."""
    item = audio_q.get()
    if isinstance(item, Exception):
        raise item
    if item is END:
        return
    pcm = PCMBuffer(sd)
    pcm.pending.append(item)
    finished = threading.Event()
    def report_events():
        while pcm.events:
            timestamp, kind, chunk = pcm.events.popleft()
            if kind == 'first':
                log('FIRST PCM supplied to output callback (not acoustic latency)', timestamp)
                endpoint = getattr(args, 'endpoint_time', None)
                if endpoint is not None:
                    log(f'VAD endpoint -> first PCM: {(timestamp-endpoint)*1000:.1f} ms', timestamp)
            else:
                log('PLAY > '+chunk, timestamp)
    # Prefill before opening. Native callback supplies every output block.
    eof = False
    while not eof:
        try:
            item = audio_q.get_nowait()
        except queue.Empty:
            break
        if isinstance(item, Exception):
            raise item
        pcm.pending.append(item)
        eof = item is END
    with sd.OutputStream(samplerate=SR, channels=1, dtype='float32',
                         device=device_id(args.device), blocksize=0,
                         latency=args.audio_latency_ms/1000,
                         callback=pcm.callback, finished_callback=finished.set,
                         prime_output_buffers_using_stream_callback=False) as stream:
        try:
            while not finished.is_set():
                report_events()
                if eof:
                    finished.wait(.02)
                else:
                    try:
                        item = audio_q.get(timeout=.02)
                    except queue.Empty:
                        item = None
                    if isinstance(item, Exception):
                        raise item
                    if item is not None:
                        pcm.pending.append(item)
                        eof = item is END
                if not stream.active and not finished.is_set():
                    # Callback errors must not strand the main thread forever.
                    if not finished.wait(.2):
                        raise RuntimeError('Audio stream stopped unexpectedly')
        except BaseException:
            stream.abort()
            raise
    report_events()
    log(f'AUDIO | driver underflow callbacks={pcm.underruns} | '
        f'queue starvation silence={pcm.gap_frames/SR*1000:.1f} ms')



def play_pulse(args, audio_q, log, stop=None):
    """Cancelable PCM writes and drain. On interrupt kill only our pacat."""
    import numpy as np
    stop = stop if stop is not None else threading.Event()
    def next_item():
        while not stop.is_set():
            try:
                return audio_q.get(timeout=.02)
            except queue.Empty:
                pass
        return END
    item = next_item()
    if stop.is_set() or item is END:
        return
    if isinstance(item, Exception):
        raise item
    binary = shutil.which('pacat')
    if binary is None:
        raise RuntimeError('pacat missing: sudo apt install pulseaudio-utils')
    cmd = [binary, '--playback', '--raw', '--format=s16le',
           f'--rate={SR}', '--channels=1',
           f'--latency-msec={args.audio_latency_ms}',
           '--client-name=NurseRobot', '--stream-name=TinyVoca-TTS']
    if args.pulse_sink:
        cmd.append('--device=' + args.pulse_sink)
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, bufsize=0)
    first = True
    total_bytes = 0
    try:
        fd = proc.stdin.fileno()
        os.set_blocking(fd, False)
        while item is not END and not stop.is_set():
            if isinstance(item, Exception):
                raise item
            chunk, audio = item
            pcm = np.ascontiguousarray(np.rint(np.clip(audio,-1,1)*32767), dtype='<i2')
            data = memoryview(pcm).cast('B')
            if data:
                log('QUEUE TO PULSE > '+chunk)
            while data and not stop.is_set():
                if proc.poll() is not None:
                    raise RuntimeError(f'pacat exited with status {proc.returncode}')
                if not select.select([], [fd], [], .02)[1]:
                    continue
                try:
                    stamp = time.perf_counter()
                    n = os.write(fd, data[:4096])
                except BlockingIOError:
                    continue
                if n <= 0:
                    raise BrokenPipeError('pacat accepted no PCM data')
                if first:
                    log('FIRST PCM written to pacat pipe (not acoustic latency)', stamp)
                    endpoint = getattr(args, 'endpoint_time', None)
                    if endpoint is not None:
                        log(f'VAD endpoint -> first PCM: {(stamp-endpoint)*1000:.1f} ms', stamp)
                    first = False
                total_bytes += n
                data = data[n:]
            item = next_item()
        if not stop.is_set():
            proc.stdin.close()
            deadline = time.monotonic()+max(10.0,total_bytes/(2*SR)+5.0)
            while not stop.is_set() and proc.poll() is None:
                if time.monotonic() > deadline:
                    raise RuntimeError('pacat drain timeout')
                stop.wait(.02)
            if not stop.is_set():
                if proc.returncode != 0:
                    raise RuntimeError(f'pacat exited with status {proc.returncode}')
                log(f'AUDIO | backend=pulse | PCM={total_bytes/(2*SR):.3f}s | drain=OK | driver underflow=not measured')
    finally:
        # SIGKILL avoids a graceful drain of the remaining utterance.
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        if not proc.stdin.closed:
            proc.stdin.close()
        if stop.is_set():
            log('[BARGE-IN] Pulse stream closed; queued speech discarded (device tail not measured)')


def play_buffered(args, sd, audio_q, log, stop=None):
    if args.audio_backend == 'pulse':
        return play_pulse(args, audio_q, log, stop)
    return play_portaudio(args, sd, audio_q, log)


def say_local(args, tts, text):
    print('Robot:', text, flush=True)
    if tts is None:
        return
    np, sd, synthesize = tts
    audio = synthesize(text)
    if not len(audio):
        return
    q = queue.Queue()
    q.put((text, min_pause(audio, pause_ms(text, args), np)))
    q.put(END)
    started = time.perf_counter()
    def log(msg, timestamp=None):
        print(f'[{(time.perf_counter() if timestamp is None else timestamp)-started:7.3f}s] {msg}', flush=True)
    play_buffered(args, sd, q, log)


def folded(text):
    return ''.join(c for c in unicodedata.normalize('NFD', text.casefold())
                   if not unicodedata.combining(c)).replace('đ', 'd')


def wake_tail(text):
    """Match only at beginning, using ASR transcript (not acoustic KWS)."""
    words = list(re.finditer(r'[^\W_]+', text, re.UNICODE))
    tokens = [folded(m.group()) for m in words]
    for prefix in (('robot', 'oi'), ('ro', 'bot', 'oi')):
        if tuple(tokens[:len(prefix)]) == prefix:
            return text[words[len(prefix)-1].end():].lstrip(' ,.!?:;…-')
    return None


def session_exit(text):
    plain = ' '.join(re.findall(r'[^\W_]+', folded(text)))
    return plain in {'tam biet', 'ket thuc hoi thoai', 'thoi khong noi nua',
                     'dung hoi thoai', 'ngung hoi thoai'}


def chat_turn(args, messages, tts, stop=None):
    stop = stop if stop is not None else threading.Event()
    start = time.perf_counter()
    first = None
    answer = []
    if args.text_only:
        final = None
        print('Robot: ', end='', flush=True)
        for ev in ollama_stream(args, messages, stop):
            delta = ev.get('message', {}).get('content', '')
            if delta:
                if first is None:
                    first = time.perf_counter()-start
                answer.append(delta)
                print(delta, end='', flush=True)
            if ev.get('done'):
                final = ev
        print(f'\nTTFT (first visible content): {first*1000:.1f} ms' if first is not None else '\nNo visible content')
        if final:
            metrics(final)
        return ''.join(answer)

    np, sd, synthesize = tts
    text_q, audio_q = queue.Queue(), queue.Queue()
    errors, stats = [], {}
    lock = threading.Lock()
    def log(msg, timestamp=None):
        with lock:
            print(f'[{(time.perf_counter() if timestamp is None else timestamp)-start:7.3f}s] {msg}', flush=True)
    def producer():
        segmenter = Segmenter()
        try:
            for ev in ollama_stream(args, messages, stop):
                if stop.is_set():
                    break
                delta = ev.get('message', {}).get('content', '')
                if delta:
                    if not answer:
                        log('LLM first visible content (TTFT)')
                    answer.append(delta)
                    for chunk in segmenter.feed(delta):
                        if stop.is_set():
                            break
                        log('TEXT > '+chunk)
                        text_q.put(chunk)
                if ev.get('done'):
                    stats.update(ev)
                    log('LLM done')
            if not stop.is_set():
                for chunk in segmenter.feed(final=True):
                    log('TEXT > '+chunk)
                    text_q.put(chunk)
        except Exception as exc:
            errors.append(exc)
            audio_q.put(exc)
        finally:
            text_q.put(END)
    def worker():
        try:
            while not stop.is_set():
                chunk = text_q.get()
                if chunk is END or stop.is_set():
                    break
                t = time.perf_counter()
                audio = synthesize(chunk)
                if stop.is_set():
                    break
                elapsed = time.perf_counter()-t
                if not len(audio):
                    log(f'SKIP > No synthesizable phonemes: {chunk!r}')
                    continue
                dur = len(audio)/SR
                log(f'TTS  > {elapsed*1000:.1f} ms | audio={dur:.2f}s | RTF={elapsed/dur:.4f}')
                audio_q.put((chunk, min_pause(audio, pause_ms(chunk, args), np)))
        except Exception as exc:
            errors.append(exc)
            audio_q.put(exc)
        finally:
            audio_q.put(END)
    p = threading.Thread(target=producer, daemon=True)
    w = threading.Thread(target=worker, daemon=True)
    p.start(); w.start()
    try:
        play_buffered(args, sd, audio_q, log, stop)
        interrupted = stop.is_set()
    finally:
        stop.set()
        text_q.put(END)
        p.join(timeout=3)
        w.join(timeout=3)
    if p.is_alive() or w.is_alive():
        raise RuntimeError("Previous LLM/TTS worker did not stop; exiting to avoid overlapping turns")
    if interrupted:
        print("[BARGE-IN] Response interrupted; partial answer not saved to history.", flush=True)
        return ""
    if errors:
        raise errors[0]
    if stats:
        metrics(stats)
    result = ''.join(answer)
    print('Robot:', result)
    return result


ASR_SR = 16000


def device_id(value):
    return int(value) if value is not None and value.isdecimal() else value


def load_asr(args, sherpa):
    root = Path(args.asr_dir).expanduser()
    files = dict(encoder=root/'encoder.int8.onnx', decoder=root/'decoder.onnx',
                 joiner=root/'joiner.int8.onnx', tokens=root/'tokens.txt')
    for path in files.values():
        if not path.is_file():
            raise FileNotFoundError(f'Missing ZipFormer file: {path} (check --asr-dir)')
    t = time.perf_counter()
    recognizer = sherpa.OfflineRecognizer.from_transducer(
        **{k: str(v) for k, v in files.items()}, num_threads=args.stt_threads,
        sample_rate=ASR_SR, feature_dim=80, decoding_method='greedy_search',
        provider='cpu', debug=False)
    print(f'ZipFormer load: {(time.perf_counter()-t)*1000:.1f} ms')
    return recognizer



def pactl(*argv):
    try:
        return subprocess.run(['pactl', *argv], check=True, capture_output=True,
                              text=True, timeout=10).stdout.strip()
    except subprocess.CalledProcessError as exc:
        raise RuntimeError(f'pactl {" ".join(argv)}: {exc.stderr.strip()}') from exc


class EchoCancel:
    """Own exactly one temporary module, using explicit master and virtual devices."""
    def __init__(self, args):
        self.args = args
        self.module = None
        self.source = f'nurse_aec_source_{os.getpid()}'
        self.sink = f'nurse_aec_sink_{os.getpid()}'

    def start(self):
        self.raw_source = self.args.aec_source_master or pactl('get-default-source')
        self.raw_sink = self.args.aec_sink_master or self.args.pulse_sink or pactl('get-default-sink')
        if self.raw_source.endswith('.monitor'):
            raise RuntimeError('Default source is a sink monitor, not a microphone; use --aec-source-master')
        if self.raw_source.startswith('nurse_aec_') or self.raw_sink.startswith('nurse_aec_'):
            raise RuntimeError('Choose physical AEC masters explicitly; refusing nested NurseRobot AEC')
        print(f'[AEC] Physical microphone: {self.raw_source}\n[AEC] Physical speaker: {self.raw_sink}')
        # pactl joins module argument strings; retain quotes around the nested aec_args.
        config = {'off': 'analog_gain_control=0 digital_gain_control=0',
                  'analog': 'analog_gain_control=1 digital_gain_control=0',
                  'digital': 'analog_gain_control=0 digital_gain_control=1'}[self.args.aec_agc]
        config += ' noise_suppression=1 high_pass_filter=1'
        print(f'[AEC] AGC={self.args.aec_agc} | noise suppression=on | high-pass=on')
        module = pactl('load-module', 'module-echo-cancel', 'aec_method=webrtc',
                       'source_master='+self.raw_source, 'sink_master='+self.raw_sink,
                       'source_name='+self.source, 'sink_name='+self.sink,
                       'aec_args="'+config+'"')
        if not module.isdecimal():
            raise RuntimeError(f'Unexpected module ID: {module!r}')
        self.module = module
        # Some servers publish their virtual devices asynchronously.
        for _ in range(30):
            sources = {line.split()[1] for line in pactl('list','short','sources').splitlines() if len(line.split()) >= 2}
            sinks = {line.split()[1] for line in pactl('list','short','sinks').splitlines() if len(line.split()) >= 2}
            if self.source in sources and self.sink in sinks:
                self.args.pulse_sink = self.sink
                print(f'[AEC] WebRTC module={module} | source={self.source} | sink={self.sink}')
                return
            time.sleep(.1)
        raise RuntimeError('AEC module loaded but virtual source/sink not found')

    def close(self):
        if self.module is not None:
            module, self.module = self.module, None
            try:
                pactl('unload-module', module)
                print(f'[AEC] Unloaded module {module}')
            except Exception as exc:
                print(f'[AEC] Cleanup warning: {exc}; try pactl unload-module {module}', file=sys.stderr)


class PulseCapture:
    """Continuous native Pulse capture. Discard old frames, never block audio server.

    Normal mode keeps at most 8 x 32 ms blocks; no recording is saved.
    Diagnostic mode additionally keeps bounded samples for WAV export.
    """
    def __init__(self, source, np, latency_ms, block=512, record=False):
        self.np, self.block = np, block
        self.q = queue.Queue(maxsize=8)
        self.stop = threading.Event()
        self.error = None
        self.record = record
        self.recorded = []
        self.record_limit = 60*ASR_SR//block
        self.proc = subprocess.Popen([
            'parec', '--record', '--raw', '--format=s16le', f'--rate={ASR_SR}',
            '--channels=1', f'--latency-msec={latency_ms}', '--device='+source,
            '--client-name=NurseRobot', '--stream-name=AEC-Microphone'],
            stdout=subprocess.PIPE)
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        try:
            while not self.stop.is_set():
                data = self.proc.stdout.read(self.block*2)
                if len(data) != self.block*2:
                    if not self.stop.is_set():
                        raise RuntimeError('parec ended unexpectedly; check AEC source and pactl info')
                    break
                samples = self.np.frombuffer(data, dtype='<i2').astype(self.np.float32)/32768.0
                if self.record and len(self.recorded) < self.record_limit:
                    self.recorded.append(data)
                try:
                    self.q.put_nowait((samples, False))
                except queue.Full:
                    try:
                        self.q.get_nowait()
                    except queue.Empty:
                        pass
                    # The dropped block marks a discontinuity; reset VAD when read.
                    try:
                        self.q.put_nowait((samples, True))
                    except queue.Full:
                        pass
        except Exception as exc:
            self.error = exc

    def flush(self):
        while True:
            try:
                self.q.get_nowait()
            except queue.Empty:
                return

    def read(self, block):
        if block != self.block:
            raise ValueError('Unexpected AEC block size')
        deadline = time.monotonic() + 5.0
        while not self.stop.is_set():
            if self.error is not None:
                raise self.error
            if time.monotonic() >= deadline:
                raise RuntimeError('No PCM from AEC source for 5 seconds; check source and microphone')
            try:
                return self.q.get(timeout=.2)
            except queue.Empty:
                if self.proc.poll() is not None:
                    raise RuntimeError('parec exited unexpectedly')
        raise RuntimeError('AEC capture closed')

    def close(self):
        self.stop.set()
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.thread.join(timeout=2)
        self.proc.stdout.close()

    def save(self, path):
        if not self.recorded:
            raise RuntimeError('No diagnostic audio captured')
        with wave.open(str(path), 'wb') as wav:
            wav.setnchannels(1)
            wav.setsampwidth(2)
            wav.setframerate(ASR_SR)
            wav.writeframes(b''.join(self.recorded))


def aec_diagnostic(args, echo, tts):
    """Explicitly requested local raw/cleaned recording, no LLM or ASR."""
    np, sd, synthesize = tts
    raw = clean = None
    target = Path(args.aec_test_dir).expanduser()
    target.mkdir(parents=True, exist_ok=True)
    try:
        raw = PulseCapture(echo.raw_source, np, args.aec_capture_latency_ms, record=True)
        clean = PulseCapture(echo.source, np, args.aec_capture_latency_ms, record=True)
        # Verify both streams produce frames before testing.
        raw.read(512); clean.read(512)
        print('[AEC TEST] Keep quiet for the first playback; optional second run speak over the robot.')
        time.sleep(.5)
        q = queue.Queue()
        phrase = 'Dạ, em là rô bốt hỗ trợ y tá. Anh có nghe rõ tiếng em không ạ?'
        audio = synthesize(phrase)
        if not len(audio):
            raise RuntimeError('No TTS audio for diagnostic')
        for _ in range(3):
            q.put((phrase, min_pause(audio, 300, np)))
        q.put(END)
        play_buffered(args, sd, q, lambda msg, timestamp=None: print(msg, flush=True))
        time.sleep(.5)
        if raw.error or clean.error:
            raise RuntimeError(f'Capture error: {raw.error or clean.error}')
    finally:
        if clean is not None:
            clean.close()
        if raw is not None:
            raw.close()
    raw.save(target/'mic_raw.wav')
    clean.save(target/'mic_aec.wav')
    print(f'[AEC TEST] Saved {target / "mic_raw.wav"} and {target / "mic_aec.wav"}')
    print('[AEC TEST] Compare audible echo and near-end speech; recordings are not time-aligned ERLE measurements.')

def vad_energy(audio, np, threshold=None):
    """Segment RMS and p90 frame RMS, in dBFS. Optional post-VAD energy check.

    Not a speech classifier: loud noise can pass and quiet speech can fail.
    The gate never modifies samples or the Silero recurrent state.
    """
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    if not x.size:
        return -120.0, -120.0, 0, False
    rms = float(20 * np.log10(max(float(np.sqrt(np.mean(x*x))), 1e-6)))
    n = x.size // 512
    frames = x[:n*512].reshape(n,512) if n else x.reshape(1,-1)
    levels = 20*np.log10(np.maximum(np.sqrt(np.mean(frames*frames, axis=1)), 1e-6))
    p90 = float(np.percentile(levels, 90))
    if threshold is None:
        return rms, p90, 0, True
    above = int(np.count_nonzero(levels >= threshold))
    return rms, p90, above, above >= 3 and p90 >= threshold


class MicrophoneVAD:
    """Load Silero once; reset utterance state each time the mic opens.

    Supports both legacy and stream-based sherpa-onnx VAD APIs. The newer API
    can resample native microphone rates internally; the legacy API uses 16k.
    AEC capture runs continuously; separate VAD instances consume in alternating dialogue states.
    """
    def __init__(self, args, sherpa, sd, np, capture=None):
        self.args, self.sd, self.np = args, sd, np
        self.capture = capture
        self.candidates = self.rejected = 0
        path = Path(args.vad_model).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f'Missing Silero VAD: {path}')
        cfg = sherpa.VadModelConfig()
        cfg.silero_vad.model = str(path)
        cfg.silero_vad.threshold = args.vad_threshold
        cfg.silero_vad.min_silence_duration = args.vad_silence_ms / 1000
        cfg.silero_vad.min_speech_duration = args.vad_min_speech_ms / 1000
        cfg.silero_vad.max_speech_duration = args.vad_max_speech_s
        cfg.silero_vad.window_size = 512
        cfg.sample_rate = ASR_SR
        cfg.num_threads = args.vad_threads
        cfg.provider = 'cpu'
        cfg.debug = False
        self.window = cfg.silero_vad.window_size
        t = time.perf_counter()
        self.vad = sherpa.VoiceActivityDetector(
            cfg, buffer_size_in_seconds=max(30.0, args.vad_max_speech_s + 10))
        self.new_api = callable(getattr(self.vad, 'create_stream', None))
        if not self.new_api and args.mic_rate != ASR_SR:
            raise ValueError('This sherpa-onnx VAD API needs --mic-rate 16000; use a PulseAudio/default device.')
        self.device = device_id(args.mic_device)
        if capture is None:
            sd.check_input_settings(device=self.device, channels=1, dtype='float32', samplerate=args.mic_rate)
        print(f'Silero VAD load: {(time.perf_counter()-t)*1000:.1f} ms | '
              f'API={"stream" if self.new_api else "legacy"} | mic={args.mic_rate} Hz')

    def listen(self, deadline=None, stop_event=None, flush=True, quiet=False):
        """Return one completed speech segment and endpoint wall-clock timestamp."""
        vad, args, np = self.vad, self.args, self.np
        state = vad.create_stream() if self.new_api else None
        if state is None:
            vad.reset()
        started = False
        # One 32 ms read at the microphone sample rate. New API resamples if needed.
        block = max(1, round(self.window * args.mic_rate / ASR_SR))
        if self.capture is not None:
            if flush:
                self.capture.flush()  # discard stale frames
            context = nullcontext(self.capture)
        else:
            context = self.sd.InputStream(device=self.device, samplerate=args.mic_rate,
                                          channels=1, dtype='float32', blocksize=block)
        with context as mic:
            if not quiet:
                print('\n[LISTENING] Mời anh nói...', flush=True)
            while True:
                if stop_event is not None and stop_event.is_set():
                    return None, None
                if deadline is not None and not started and time.monotonic() >= deadline:
                    return None, None
                frames, overflow = mic.read(block)
                if stop_event is not None and stop_event.is_set():
                    return None, None
                if overflow:
                    print('[WARN] Microphone overflow; discarding interrupted utterance.', flush=True)
                    if state is None:
                        vad.reset()
                    else:
                        vad.reset(state)
                    started = False
                    continue
                samples = np.ascontiguousarray(frames.reshape(-1), dtype=np.float32)
                if state is None:
                    vad.accept_waveform(samples)
                    active = vad.is_speech_detected()
                    ready = not vad.empty()
                else:
                    state.accept_waveform(args.mic_rate, samples)
                    while vad.is_ready(state):
                        vad.process(state)
                    active = vad.is_speech_detected(state)
                    ready = not vad.empty(state)
                if active and not started:
                    started = True
                    if not quiet:
                        print('[VAD] Phát hiện giọng nói...', flush=True)
                if ready:
                    endpoint = time.perf_counter()
                    segment = vad.front if state is None else vad.front_of(state)
                    audio = np.asarray(segment.samples, dtype=np.float32).copy()
                    if state is None:
                        vad.pop()
                    else:
                        vad.pop(state)
                    if audio.size:
                        self.candidates += 1
                        rms, p90, above, accepted = vad_energy(audio, np, args.vad_min_rms_dbfs)
                        print(f'[VAD] Kết thúc đoạn nói | audio={audio.size/ASR_SR:.3f}s | RMS={rms:.1f} dBFS | frame P90={p90:.1f} dBFS', flush=True)
                        if args.vad_dump_dir:
                            folder = Path(args.vad_dump_dir).expanduser()
                            folder.mkdir(parents=True, exist_ok=True)
                            name = f'{time.time_ns()}_{self.candidates:04d}_{"pass" if accepted else "reject"}.wav'
                            with wave.open(str(folder/name), 'wb') as wav:
                                wav.setnchannels(1); wav.setsampwidth(2); wav.setframerate(ASR_SR)
                                wav.writeframes((np.clip(audio,-1,1)*32767).astype('<i2').tobytes())
                        if accepted:
                            return audio, endpoint
                        self.rejected += 1
                        print(f'[VAD FILTER] Reject low energy | frames above threshold={above} | gate={args.vad_min_rms_dbfs:g} dBFS', flush=True)
                    started = False


def transcribe(recognizer, audio):
    t = time.perf_counter()
    stream = recognizer.create_stream()
    stream.accept_waveform(ASR_SR, audio)
    recognizer.decode_stream(stream)
    text = stream.result.text.strip()
    elapsed = time.perf_counter()-t
    duration = len(audio)/ASR_SR
    print(f'[STT] {elapsed*1000:.1f} ms | RTF={elapsed/duration:.4f}' if duration else '[STT] Empty audio')
    # The existing Vietnamese ZipFormer emits uppercase text; lowercasing
    # avoids shouting in the LLM prompt and preserves Vietnamese diacritics.
    return text.lower()


def interrupt_tail(text):
    """Strict leading keyword, preserve optional follow-up and accents."""
    words = list(re.finditer(r'[^\W_]+', text, re.UNICODE))
    tokens = [folded(m.group()) for m in words]
    for prefix in (('khoan','da'), ('dung','lai'), ('robot','oi'), ('ro','bot','oi')):
        if tuple(tokens[:len(prefix)]) == prefix:
            return text[words[len(prefix)-1].end():].lstrip(' ,.!?:;…-')
    return None


class BargeMonitor:
    """One reader of shared AEC capture per state; no VAD-only interruption."""
    def __init__(self, microphone, recognizer):
        self.microphone, self.recognizer = microphone, recognizer
        self.done = threading.Event()
        self.cancel = threading.Event()
        self.tail = None
        self.endpoint = None
        self.error = None
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        try:
            flush = True
            while not self.done.is_set() and not self.cancel.is_set():
                audio, endpoint = self.microphone.listen(stop_event=self.done, flush=flush, quiet=True)
                flush = False
                if audio is None or self.done.is_set() or self.cancel.is_set():
                    return
                text = transcribe(self.recognizer, audio)
                if self.done.is_set() or self.cancel.is_set():
                    return
                tail = interrupt_tail(text)
                if tail is not None:
                    self.tail, self.endpoint = tail, endpoint
                    self.cancel.set()
                    print(f'[BARGE-IN] Keyword accepted: {text!r}; cancel requested', flush=True)
                    return
                print(f'[BARGE-IN] Ignored: {text or "[empty]"}', flush=True)
        except Exception as exc:
            self.error = exc
            self.cancel.set()

    def start(self):
        self.thread.start()

    def close(self):
        self.done.set()
        self.thread.join(timeout=6)
        if self.thread.is_alive():
            raise RuntimeError('Barge-in capture did not stop; refusing concurrent microphone access')
        if self.error is not None:
            raise self.error


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument('--model', default='qwen3:4b-instruct-2507-q4_K_M')
    p.add_argument('--url', default='http://127.0.0.1:11434')
    p.add_argument('--prompt', help='One-shot typed question (no microphone)')
    p.add_argument('--keyboard', action='store_true', help='Interactive typed questions')
    p.add_argument('--text-only', action='store_true', help='Disable TTS playback')
    p.add_argument('--stt-only', action='store_true', help='Test microphone, VAD and ZipFormer only')
    p.add_argument('--list-devices', action='store_true')
    p.add_argument('--audio-test', action='store_true', help='Test local TTS and playback only, without ASR or Ollama')
    p.add_argument('--num-ctx', type=int, default=4096)
    p.add_argument('--num-predict', type=int, default=160)
    p.add_argument('--temperature', type=float, default=0.4)
    p.add_argument('--llm-threads', type=int, default=None)
    p.add_argument('--threads', type=int, default=1, help='TinyVoca ONNX threads')
    p.add_argument('--voice', type=int, choices=[0,1,2], default=2)
    p.add_argument('--speed', type=float, default=1.0)
    p.add_argument('--model-pause', type=float, default=1.0)
    p.add_argument('--comma-ms', type=int, default=140)
    p.add_argument('--period-ms', type=int, default=300)
    p.add_argument('--semicolon-ms', type=int, default=220)
    p.add_argument('--device', default=None, help='PortAudio output device name or index')
    p.add_argument('--audio-backend', choices=['pulse', 'portaudio'], default='pulse')
    p.add_argument('--pulse-sink', default=None, help='PulseAudio sink name (pactl list short sinks)')
    p.add_argument('--mic-device', default=None, help='Audio input device name or index')
    p.add_argument('--mic-rate', type=int, default=16000, help='Mic sample rate (legacy VAD requires 16000)')
    assets = Path(__file__).resolve().parent
    p.add_argument('--asr-dir', default=os.environ.get('NURSE_ASR_DIR', str(assets/'models/zipformer')))
    p.add_argument('--vad-model', default=os.environ.get('NURSE_VAD_MODEL', str(assets/'models/vad/silero_vad.onnx')))
    p.add_argument('--tinyvoca-root', default=os.environ.get('TINYVOCA_ROOT', str(assets/'vendor/tiny-voca-vi')))
    p.add_argument('--tts-model', default=os.environ.get('NURSE_TTS_MODEL', str(assets/'models/tinyvoca/tiny-voca-v0.2.2.onnx')), help='Override TinyVoca ONNX model path')
    p.add_argument('--stt-threads', type=int, default=2)
    p.add_argument('--vad-threads', type=int, default=1)
    p.add_argument('--vad-threshold', type=float, default=0.5)
    p.add_argument('--vad-silence-ms', type=int, default=400)
    p.add_argument('--vad-min-speech-ms', type=int, default=250)
    p.add_argument('--vad-min-rms-dbfs', type=float, default=None, help='Optional post-VAD gate, e.g. -45; disabled by default')
    p.add_argument('--vad-dump-dir', help='Explicit opt-in: save candidate audio WAVs locally for debugging')
    p.add_argument('--pulse-mic', help='Capture named raw PulseAudio source without AEC, for comparison')
    p.add_argument('--vad-max-speech-s', type=float, default=20.0)
    p.add_argument('--audio-latency-ms', type=int, default=120, help='Requested output latency (audio server/driver may choose another value)')
    p.add_argument('--session-timeout', type=float, default=15.0, help='Seconds of inactivity after playback before returning to wake mode')
    p.add_argument('--no-wake-word', action='store_true', help='Always respond in microphone mode, like V1')
    p.add_argument('--cooldown-ms', type=int, default=250, help='Wait after playback before reopening microphone')
    p.add_argument('--aec', action='store_true', help='Enable WebRTC echo cancellation via PulseAudio')
    p.add_argument('--barge-in', action='store_true', help='Interrupt LLM replies on a recognized leading keyword; requires AEC')
    p.add_argument('--barge-threshold', type=float, default=0.75)
    p.add_argument('--barge-min-speech-ms', type=int, default=250)
    p.add_argument('--barge-silence-ms', type=int, default=250)
    p.add_argument('--barge-min-rms-dbfs', type=float, default=-40.0)
    p.add_argument('--aec-agc', choices=['off','analog','digital'], default='off', help='WebRTC automatic gain control; analog matches original PulseAudio default')
    p.add_argument('--aec-source-master', help='Physical PulseAudio microphone name')
    p.add_argument('--aec-sink-master', help='Physical PulseAudio speaker name')
    p.add_argument('--aec-capture-latency-ms', type=int, default=40)
    p.add_argument('--aec-test', action='store_true', help='Record raw and AEC mic while TTS plays (no LLM/ASR)')
    p.add_argument('--aec-test-dir', default='aec_test')
    p.add_argument('--navigation', action='store_true', help='Connect recognized text to Qwen Navigation Agent')
    p.add_argument('--nav-execute', action='store_true', help='Allow a target-confirmed Gazebo navigation test')
    p.add_argument('--nav-allow-unverified', action='store_true', help='Allow unverified poses only in supervised Gazebo')
    p.add_argument('--nav-workspace', default=str(Path(__file__).resolve().parent.parent))
    p.add_argument('--nav-agent-dir', default=str(Path(__file__).resolve().parent))
    p.add_argument('--nav-python', default='/usr/bin/python3', help='System Python with sourced ROS 2, separate from audio venv')
    p.add_argument('--nav-timeout', type=float, default=300)
    args = p.parse_args()
    if (args.nav_execute or args.nav_allow_unverified) and not args.navigation:
        p.error('--nav-execute/--nav-allow-unverified require --navigation')
    if args.navigation:
        if args.url.rstrip('/') != 'http://127.0.0.1:11434':
            p.error('Navigation worker currently uses local Ollama at http://127.0.0.1:11434')
        if args.barge_in:
            p.error('Navigation mode uses half-duplex TTS + voice stop during motion. Omit --barge-in; --aec is supported.')
        if args.stt_only or args.audio_test or args.aec_test or args.list_devices:
            p.error('--navigation cannot be combined with audio-only diagnostics')
        if args.nav_execute and args.no_wake_word and not (args.keyboard or args.prompt):
            p.error('Wake phrase is required for voice movement')
        if not 0 < args.nav_timeout < 3600:
            p.error('Invalid --nav-timeout')
    if args.aec_test:
        args.aec = True
    if args.barge_in:
        if not args.aec or args.stt_only or args.text_only or args.keyboard or args.prompt is not None or args.aec_test or args.audio_test:
            p.error('--barge-in requires --aec and normal voice dialogue')
        if not 0 < args.barge_threshold < 1 or min(args.barge_min_speech_ms,args.barge_silence_ms) < 32 or not -100 <= args.barge_min_rms_dbfs <= 0 or args.barge_min_speech_ms/1000 >= args.vad_max_speech_s:
            p.error('Invalid barge-in VAD settings')
    if args.list_devices:
        import sounddevice as sd
        print(sd.query_devices())
        return 0
    if min(args.threads,args.stt_threads,args.vad_threads,args.num_ctx,args.num_predict,args.mic_rate) < 1 or args.speed <= 0 or args.model_pause < 0 or min(args.comma_ms,args.period_ms,args.semicolon_ms,args.cooldown_ms) < 0 or (args.llm_threads is not None and args.llm_threads < 1):
        p.error('Invalid threads, context, rate, speed or pause')
    if not 0 < args.vad_threshold < 1 or args.vad_silence_ms < 32 or args.vad_min_speech_ms < 32 or not args.vad_min_speech_ms/1000 < args.vad_max_speech_s <= 120:
        p.error('Invalid VAD settings')
    if args.vad_min_rms_dbfs is not None and not -100 <= args.vad_min_rms_dbfs <= 0:
        p.error('--vad-min-rms-dbfs must be between -100 and 0')
    if args.pulse_mic is not None:
        if args.aec or args.mic_device is not None or args.mic_rate != ASR_SR:
            p.error('--pulse-mic requires no AEC, no PortAudio mic device and 16000 Hz')
        if shutil.which('parec') is None:
            p.error('--pulse-mic requires parec (pulseaudio-utils)')
    if args.audio_test and (args.text_only or args.stt_only):
        p.error('--audio-test requires TTS playback')
    typed = args.keyboard or args.prompt is not None or args.audio_test or args.aec_test
    if typed and args.stt_only:
        p.error('--stt-only requires microphone mode')
    if args.audio_latency_ms < 10 or args.session_timeout <= 0:
        p.error('Audio latency must be >=10 ms; session timeout must be positive')
    if not args.text_only and not args.stt_only and args.audio_backend == 'pulse':
        if args.device is not None:
            p.error('--device requires --audio-backend portaudio; for PulseAudio use --pulse-sink')
        if shutil.which('pacat') is None:
            p.error('pacat missing: sudo apt install pulseaudio-utils, or use --audio-backend portaudio')
    if args.aec:
        if args.audio_backend != 'pulse' or args.mic_rate != ASR_SR or args.mic_device is not None or args.device is not None:
            p.error('AEC requires pulse backend, --mic-rate 16000 and Pulse master names (not PortAudio device IDs)')
        if args.aec_capture_latency_ms < 10:
            p.error('--aec-capture-latency-ms must be >=10')
        if args.text_only or (typed and not args.aec_test):
            p.error('Use --aec with microphone voice mode or --aec-test')
        if any(shutil.which(x) is None for x in ('pactl','parec','pacat')):
            p.error('AEC requires pulseaudio-utils (pactl, parec, pacat)')
    history = []
    session_deadline = None
    wake_enabled = not typed and not args.stt_only and not args.no_wake_word
    echo = capture = None
    microphone = barge_mic = None
    pending = None
    stt_count = empty_count = 0
    nav = None
    try:
        if args.navigation:
            from voice_nav_bridge import VoiceNavClient, is_stop
            nav = VoiceNavClient(args)
        if args.aec:
            echo = EchoCancel(args)
            echo.start()
        microphone = recognizer = None
        if not typed:
            import numpy as np
            import sounddevice as sd
            import sherpa_onnx as sherpa
            recognizer = load_asr(args, sherpa)
            if echo is not None:
                capture = PulseCapture(echo.source, np, args.aec_capture_latency_ms)
                capture.read(512)  # verify the virtual microphone produces audio
            elif args.pulse_mic is not None:
                capture = PulseCapture(args.pulse_mic, np, args.aec_capture_latency_ms)
                capture.read(512)
                print(f'[MIC] Raw PulseAudio source: {args.pulse_mic}')
            microphone = MicrophoneVAD(args, sherpa, sd, np, capture)
            if args.barge_in:
                barge_args = argparse.Namespace(**vars(args))
                barge_args.vad_threshold = args.barge_threshold
                barge_args.vad_min_speech_ms = args.barge_min_speech_ms
                barge_args.vad_silence_ms = args.barge_silence_ms
                barge_args.vad_min_rms_dbfs = args.barge_min_rms_dbfs
                print('[BARGE-IN] Loading separate VAD for response monitoring')
                barge_mic = MicrophoneVAD(barge_args, sherpa, sd, np, capture)
        tts = None if args.text_only or args.stt_only else load_tts(args)
        if tts is not None:
            print(f'Audio backend: {args.audio_backend} | requested latency={args.audio_latency_ms} ms')
        if args.aec_test:
            aec_diagnostic(args, echo, tts)
            return 0
        if args.audio_test:
            for phrase in ('Dạ, em nghe nè!', 'Em là robot hỗ trợ y tá. Anh cần em giúp gì không ạ?', 'Dạ, em chào anh nha!'):
                say_local(args, tts, phrase)
            return 0
        if not typed and nav is not None:
            print('Voice mode: navigation + voice confirmation, half-duplex TTS; listen during motion. Ctrl+C requests cancellation.')
            print('[NAV] Execution enabled in Gazebo.' if args.nav_execute else '[NAV] Preview only, no motion.')
        if not typed:
            if nav is None:
                print('Voice mode: AEC + keyword barge-in, no ROS actions. Ctrl+C to stop.' if args.barge_in else 'Voice mode: AEC capture continuous, half-duplex dialogue, no barge-in/ROS actions. Ctrl+C to stop.' if args.aec else 'Voice mode: half-duplex, no AEC/barge-in, no ROS actions. Ctrl+C to stop.')
            if args.barge_in:
                print('[BARGE-IN] Enabled during LLM replies: Khoan đã / Dừng lại / Robot ơi')
            if wake_enabled:
                print(f'[IDLE] Chờ "Robot ơi" | ASR wake phrase | session={args.session_timeout:g}s')
        while True:
            if nav is not None:
                for spoken in nav.drain_events():
                    say_local(args, tts, spoken)
                    if not typed:
                        time.sleep(args.cooldown_ms/1000)
            args.endpoint_time = None
            if pending is not None:
                text, args.endpoint_time = pending
                pending = None
                print('Anh (barge-in tail):', text, flush=True)
            elif typed:
                text = args.prompt if args.prompt is not None else input('\nAnh: ').strip()
                if text == '/exit':
                    break
                if text == '/clear' and args.prompt is None:
                    history.clear()
                    print('Đã xóa lịch sử.')
                    continue
            else:
                if wake_enabled and session_deadline is not None and time.monotonic() >= session_deadline:
                    session_deadline = None
                    history.clear()
                    if nav is not None and nav.pending:
                        nav.discard()
                    print('[IDLE] Hết phiên, chờ "Robot ơi".')
                audio, args.endpoint_time = microphone.listen(
                    session_deadline if wake_enabled else None,
                    stop_event=nav.event_flag if nav is not None else None)
                if audio is None:
                    # A Nav2 terminal event interrupts the microphone read;
                    # next iteration speaks the result after closing capture.
                    if nav is not None and nav.event_flag.is_set():
                        continue
                    session_deadline = None
                    history.clear()
                    if nav is not None and nav.pending:
                        nav.discard()
                    print('[IDLE] Hết phiên, chờ "Robot ơi".')
                    continue
                text = transcribe(recognizer, audio)
                stt_count += 1
                empty_count += int(not text or not has_speech(text))
                print('Anh (STT):', text or '[empty]', flush=True)
            if not text or not has_speech(text):
                if args.prompt is not None:
                    break
                continue
            if args.stt_only:
                continue
            if wake_enabled:
                tail = wake_tail(text)
                if session_deadline is None and tail is None:
                    # An exact cancel command is accepted while moving even
                    # outside the ordinary wake session; it cannot start motion.
                    if not (nav is not None and nav.active and is_stop(text)):
                        print('[IDLE] Bỏ qua: chưa có câu gọi.')
                        continue
                if tail is not None:
                    text = tail
                    if session_deadline is None:
                        history.clear()
                        print('[SESSION] Đã kích hoạt.')
                if session_exit(text):
                    if nav is not None and nav.pending:
                        nav.discard()
                    say_local(args, tts, 'Dạ, em chào anh nha!')
                    time.sleep(args.cooldown_ms/1000)
                    session_deadline = None
                    history.clear()
                    print('[IDLE] Đã kết thúc phiên.')
                    continue
                if not has_speech(text):
                    say_local(args, tts, 'Dạ, em nghe nè!')
                    time.sleep(args.cooldown_ms/1000)
                    session_deadline = time.monotonic() + args.session_timeout
                    continue
            print('[THINKING] AEC keyword monitoring active.' if args.barge_in else '[THINKING] AEC capture active; ASR gated.' if args.aec else ('[THINKING] Microphone closed.' if not typed else '[THINKING]'), flush=True)
            if nav is not None:
                result = nav.handle(text)
                if result.get('chat'):
                    # Retain the original streaming conversation/TTS for the
                    # non-action branch, but do not let chat produce missions.
                    chat_system = SYSTEM.replace(
                        'Đây là phiên bản thử nghiệm hội thoại, chưa có công cụ điều khiển robot.',
                        'Đây là nhánh hội thoại, không có quyền điều khiển robot; nhiệm vụ do Mission Manager xử lý.')
                    messages = [{'role':'system','content':chat_system}] + history + [{'role':'user','content':text}]
                    answer = chat_turn(args, messages, tts)
                else:
                    answer = result.get('text','Dạ, em chưa hiểu yêu cầu.')
                    say_local(args, tts, answer)
                if answer:
                    history += [{'role':'user','content':text},{'role':'assistant','content':answer}]
                    history = history[-8:]
                if args.prompt is not None:
                    break
                if not typed and tts is not None:
                    time.sleep(args.cooldown_ms/1000)
                if wake_enabled:
                    session_deadline = time.monotonic() + args.session_timeout
                    print(f'[SESSION] Chờ câu tiếp theo trong {args.session_timeout:g}s.')
                continue
            messages = [{'role':'system','content':SYSTEM}] + history + [{'role':'user','content':text}]
            monitor = BargeMonitor(barge_mic, recognizer) if barge_mic is not None else None
            if monitor is None:
                answer = chat_turn(args, messages, tts)
            else:
                monitor.start()
                try:
                    answer = chat_turn(args, messages, tts, monitor.cancel)
                finally:
                    monitor.close()
                if monitor.tail is not None:
                    # No partial assistant response is added to history. If the
                    # keyword included a new request, use its transcript once.
                    if monitor.tail and has_speech(monitor.tail):
                        pending = (monitor.tail, monitor.endpoint)
                    if wake_enabled:
                        session_deadline = time.monotonic() + args.session_timeout
                    print('[BARGE-IN] Listening for the next request.', flush=True)
                    continue
            if answer:
                history += [{'role':'user','content':text},{'role':'assistant','content':answer}]
                history = history[-8:]
            if args.prompt is not None:
                break
            if not typed and tts is not None:
                time.sleep(args.cooldown_ms/1000)
            if wake_enabled:
                session_deadline = time.monotonic() + args.session_timeout
                print(f'[SESSION] Chờ câu tiếp theo trong {args.session_timeout:g}s.')
    except (EOFError, KeyboardInterrupt):
        print('\nStopped.')
    except Exception as exc:
        print(f'\nError: {type(exc).__name__}: {exc}', file=sys.stderr)
        return 1
    finally:
        if nav is not None:
            nav.close()
        if barge_mic is not None:
            print(f'[BARGE VAD SUMMARY] candidates={barge_mic.candidates} | energy_rejected={barge_mic.rejected}')
        if microphone is not None:
            print(f'[VAD SUMMARY] candidates={microphone.candidates} | energy_rejected={microphone.rejected} | STT_calls={stt_count} | empty_STT={empty_count}')
        try:
            if capture is not None:
                capture.close()
        finally:
            if echo is not None:
                echo.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
