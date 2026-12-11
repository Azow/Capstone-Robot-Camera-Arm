"""The serial link to the board: send a request, wait for its reply (stop-and-wait).

Events the board sends on its own are collected and handed out by take_events().

Debugging: set ARM_WIRE_LOG=/some/file to append every line sent and received (with a
timestamp; STATUS polls left out) to that file.
"""

import os
import time

import serial

from arm_bridge import protocol as p


class LinkError(Exception):
    """The port failed, or the board didn't answer properly. Reconnect."""


class BoardLink:

    def __init__(self, port, timeout=0.5, baud=115200):
        # The board is USB CDC, so the baud rate is ignored; the fake board is a pty.
        try:
            self._serial = serial.Serial(port, baud, timeout=timeout)
        except (serial.SerialException, OSError) as e:
            raise LinkError(str(e)) from e
        self._timeout = timeout
        self._seq = 0
        self._events = []
        self.free = 0           # free queue slots, from the latest reply
        self.text = []          # non-protocol lines (e.g. DRIVER reports) before the last reply
        self._partial = b''     # read_lines(): start of a line still arriving
        path = os.environ.get('ARM_WIRE_LOG')
        self._wire = open(path, 'a', buffering=1) if path else None
        self._quiet = set()     # seqs of STATUS polls, kept out of the wire log

    def _log_wire(self, arrow, line):
        if self._wire is None:
            return
        line = line.strip()
        first = line.split(' ', 2)
        if arrow == '>' and len(first) > 1 and first[1] == 'STATUS':
            self._quiet.add(first[0])
            return
        if arrow == '<' and first[0] in self._quiet:
            self._quiet.discard(first[0])
            return
        self._wire.write(f'{time.time():.3f} {arrow} {line}\n')

    @property
    def last_seq(self):
        return self._seq

    def close(self):
        self._serial.close()
        if self._wire is not None:
            self._wire.close()
            self._wire = None

    def request(self, command, *args, timeout=None):
        """Send one request and return its Reply (ok or not). `timeout` overrides the
        per-line wait for slow commands."""
        self._seq += 1
        seq = str(self._seq)
        self.text = []
        wait = self._timeout if timeout is None else timeout
        try:
            if wait != self._timeout:
                self._serial.timeout = wait
            out = p.format_request(seq, command, *args)
            self._log_wire('>', out)
            self._serial.write(out.encode('ascii'))
            while True:
                raw = self._serial.readline()
                if not raw.endswith(b'\n'):
                    raise LinkError(f'no reply to {command} within {wait} s')
                line = raw.decode('ascii', 'replace')
                self._log_wire('<', line)
                try:
                    message = p.parse_line(line)
                except p.ProtocolError:
                    # A report line (DRIVER ...), or a partial line left over from
                    # before a reconnect.
                    if line.strip():
                        self.text.append(line.strip())
                    continue
                if isinstance(message, p.Event):
                    self._events.append(message)
                elif message.seq == seq:
                    self.free = message.free
                    return message
                # A reply to an older request (one that timed out): skip it.
        except (serial.SerialException, OSError) as e:
            raise LinkError(str(e)) from e
        finally:
            if wait != self._timeout:
                try:
                    self._serial.timeout = self._timeout
                except (serial.SerialException, OSError):
                    pass

    def send(self, command, *args):
        """Send a request without waiting for its reply; returns its seq. For long bring-up
        commands that print as they go (arm_bench's STALLSEEK): read with read_lines()."""
        self._seq += 1
        seq = str(self._seq)
        out = p.format_request(seq, command, *args)
        self._log_wire('>', out)
        try:
            self._serial.write(out.encode('ascii'))
        except (serial.SerialException, OSError) as e:
            raise LinkError(str(e)) from e
        return seq

    def read_lines(self):
        """The complete lines that have arrived, without waiting."""
        try:
            waiting = self._serial.in_waiting
            if waiting:
                self._partial += self._serial.read(waiting)
        except (serial.SerialException, OSError) as e:
            raise LinkError(str(e)) from e
        *lines, self._partial = self._partial.split(b'\n')
        lines = [line.decode('ascii', 'replace').strip() for line in lines if line.strip()]
        for line in lines:
            self._log_wire('<', line)
        return lines

    def check(self, command, *args):
        """Like request(), but an ERR reply raises LinkError."""
        reply = self.request(command, *args)
        if not reply.ok:
            raise LinkError(f'{command} refused: {reply.code} {reply.message}'.strip())
        return reply

    def take_events(self):
        events, self._events = self._events, []
        return events
