"""XInput pad: the Xbox controller read on Windows, published as /joy in WSL.

The WSL kernel has no xpad driver, so joy_node can't see a wired Xbox controller there (and
usbipd would pass the USB device through to no driver). Windows reads it fine through XInput.
This node starts a small PowerShell loop on Windows (through WSL interop; nothing to install)
that polls XInputGetState and prints one line per poll; the node turns the latest reading into
sensor_msgs/Joy at 50 Hz.

The Joy layout is joy_node's on Jazzy (SDL game controller), so config/xbox.yaml and
arm_teleop work unchanged:
    axes:    0 left X, 1 left Y, 2 right X, 3 right Y, 4 LT, 5 RT
             sticks +1 at left / up, triggers +1 released and -1 fully pressed
    buttons: 0 A, 1 B, 2 X, 3 Y, 4 Back (View), 5 Guide (not in XInput: always 0),
             6 Start (Menu), 7 left stick, 8 right stick, 9 LB, 10 RB,
             11 dpad up, 12 down, 13 left, 14 right

Like joy_node, it stops publishing while no controller is connected, so arm_teleop times out
and locks.

    ros2 run arm_teleop xinput_pad              # first connected controller
    ros2 run arm_teleop xinput_pad --ros-args -p slot:=1
"""

import base64
import subprocess
import threading
import time

RATE = 50.0              # Hz published
STALE = 0.5              # s without a reading from Windows: treat as disconnected
POLL_MS = 5              # PowerShell poll sleep (Windows timers make it ~10-16 ms)

# XInput wButtons bits, in Joy button order (index = Joy button number). None: not in XInput.
BUTTON_BITS = (0x1000, 0x2000, 0x4000, 0x8000,      # A B X Y
               0x0020, None, 0x0010,                # Back, Guide, Start
               0x0040, 0x0080,                      # left / right stick press
               0x0100, 0x0200,                      # LB RB
               0x0001, 0x0002, 0x0004, 0x0008)      # dpad up down left right

# Prints "<slot> <packet> <buttons> <lt> <rt> <lx> <ly> <rx> <ry>" for the controller in use,
# or "none" while there isn't one. slot -1: the first connected one.
_PS_SCRIPT = r'''
$ErrorActionPreference = 'Stop'
Add-Type -TypeDefinition @"
using System; using System.Runtime.InteropServices;
public struct XG { public ushort b; public byte lt; public byte rt;
                   public short lx; public short ly; public short rx; public short ry; }
public struct XS { public uint pkt; public XG g; }
public static class XI {
    [DllImport("xinput1_4.dll")] public static extern uint XInputGetState(uint i, out XS s);
}
"@
$want = __SLOT__
$out = [Console]::Out
while ($true) {
    $line = 'none'
    $slots = if ($want -ge 0) { @($want) } else { 0..3 }
    foreach ($i in $slots) {
        $s = New-Object XS
        if ([XI]::XInputGetState($i, [ref]$s) -eq 0) {
            $g = $s.g
            $line = "$i $($s.pkt) $($g.b) $($g.lt) $($g.rt) $($g.lx) $($g.ly) $($g.rx) $($g.ry)"
            break
        }
    }
    $out.WriteLine($line)
    $out.Flush()
    Start-Sleep -Milliseconds __POLL__
}
'''


def powershell_command(slot=-1, exe='powershell.exe'):
    """The command line that starts the Windows-side reader."""
    script = _PS_SCRIPT.replace('__SLOT__', str(int(slot))).replace('__POLL__', str(POLL_MS))
    encoded = base64.b64encode(script.encode('utf-16-le')).decode('ascii')
    return [exe, '-NoProfile', '-NonInteractive', '-ExecutionPolicy', 'Bypass',
            '-EncodedCommand', encoded]


def _stick(v):
    return max(-1.0, min(1.0, v / 32767.0))


def parse_line(line):
    """One reader line -> (slot, buttons, lt, rt, lx, ly, rx, ry) ints, or None for 'none'
    or anything unreadable."""
    parts = line.split()
    if len(parts) != 9:
        return None
    try:
        slot, _packet, *values = (int(p) for p in parts)
    except ValueError:
        return None
    return (slot, *values)


def to_joy(buttons, lt, rt, lx, ly, rx, ry):
    """An XInput reading -> (axes, buttons) in joy_node's SDL layout (module docstring)."""
    axes = [-_stick(lx), _stick(ly),        # XInput: +x right, +y up; SDL/joy: +1 left, up
            -_stick(rx), _stick(ry),
            1.0 - 2.0 * lt / 255.0,         # triggers: 1 released .. -1 fully pressed
            1.0 - 2.0 * rt / 255.0]
    pressed = [int(bool(bit is not None and buttons & bit)) for bit in BUTTON_BITS]
    return axes, pressed


class XInputReader:
    """Runs the PowerShell reader and keeps its latest reading (thread-safe)."""

    def __init__(self, slot=-1, log=print, exe='powershell.exe'):
        self._cmd = powershell_command(slot, exe)
        self._log = log
        self._lock = threading.Lock()
        self._latest = None          # (reading or None, time received)
        self._proc = None
        self._running = False
        self._thread = None

    def start(self):
        self._proc = subprocess.Popen(self._cmd, stdin=subprocess.DEVNULL,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                      text=True, bufsize=1)
        self._running = True
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self):
        for line in self._proc.stdout:
            with self._lock:
                self._latest = (parse_line(line), time.monotonic())
        if self._running:
            err = self._proc.stderr.read().strip()
            self._log(f'XInput reader on Windows stopped (exit {self._proc.wait()})'
                      + (f': {err[-500:]}' if err else ''))
        self._running = False

    @property
    def alive(self):
        return self._running

    def latest(self, now=None):
        """The latest reading, or None if there is no controller or it went stale."""
        now = time.monotonic() if now is None else now
        with self._lock:
            latest = self._latest
        if latest is None or latest[0] is None or now - latest[1] > STALE:
            return None
        return latest[0]

    def stop(self):
        self._running = False
        if self._proc and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._proc.kill()


def main(args=None):
    import rclpy
    import camera_path_topics as topics
    from rclpy.node import Node
    from sensor_msgs.msg import Joy

    rclpy.init(args=args)
    node = Node('xinput_pad')
    slot = node.declare_parameter('slot', -1).value
    exe = node.declare_parameter('powershell', 'powershell.exe').value
    log = node.get_logger()
    pub = node.create_publisher(Joy, topics.JOY, 10)
    reader = XInputReader(slot, log=log.error, exe=exe)
    try:
        reader.start()
    except OSError as e:
        log.fatal(f'Cannot start {exe} (is this WSL with Windows interop on?): {e}')
        node.destroy_node()
        rclpy.try_shutdown()
        return
    log.info('Reading the Xbox controller through Windows XInput'
             + (f' (slot {slot})' if slot >= 0 else ' (first connected)'))
    state = {'connected': None}

    def tick():
        reading = reader.latest()
        connected = reading is not None
        if connected != state['connected']:
            state['connected'] = connected
            if connected:
                log.info(f'Controller connected (XInput slot {reading[0]})')
            else:
                log.warning('No controller: plug it in or turn it on (not publishing /joy)')
        if not connected:
            return
        axes, buttons = to_joy(*reading[1:])
        msg = Joy()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'xinput'
        msg.axes = axes
        msg.buttons = buttons
        pub.publish(msg)

    node.create_timer(1.0 / RATE, tick)
    try:
        while rclpy.ok() and reader.alive:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
