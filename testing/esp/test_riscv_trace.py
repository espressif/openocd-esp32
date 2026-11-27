import hashlib
import logging
import os
import re
import struct
import tempfile
import debug_backend as dbg
from debug_backend_tests import *


def get_logger():
    return logging.getLogger(__name__)


RISCV_TRACE_CHIPS = ['esp32c5', 'esp32c6', 'esp32c61', 'esp32h2', 'esp32h21', 'esp32h4', 'esp32p4', 'esp32s31']
RISCV_TRACE_DUAL_CORE_CHIPS = ['esp32h4', 'esp32p4', 'esp32s31']
WRAP_WAIT_S = 1
STREAM_WAIT_S = 2
STREAM_DURATION_MS = 1000

# .esptrace layout of both versions, mirrors src/target/espressif/esp_riscv_trace_file.c
ESPT_MAGIC = b'ESPT'
ESPT_VERSION = 1
ESPT_VERSION_STREAM = 2
ESPT_HDR = struct.Struct('<4sHH')
ESPT_HDR_SIZE = 100
ESPT_OFF_SNAPSHOT = 8
RVTS_DESC_SIZE = 32
RVTS_PARAMS_SIZE = 28
ESPT_OFF_SHA256 = ESPT_OFF_SNAPSHOT + RVTS_DESC_SIZE + RVTS_PARAMS_SIZE
SHA256_SIZE = 32
REC_HDR = struct.Struct('<BBHI')
REC_CORE_DESC = 1
REC_DATA = 2
REC_END = 3
REC_EPOCH = 4
REC_TERMINAL = 5
END_OK = 0
SEQ = struct.Struct('<I')
TERMINAL_HDR = struct.Struct('<II')
TERMINAL_CORE = struct.Struct('<BBBxI')
TERMINAL_STOP = 0
TERMINAL_RESET = 3
TERMINAL_TAG_MISMATCH = 4
TERMINAL_UNKNOWN = 0xFF

# RVOC core state and error, mirrors esp_riscv_trace_desc.h
RVOC_STATE_STOPPED = 3
RVOC_ERR_NONE = 0
RVOC_BANK_COUNT = 2

# RVTS root and core descriptor fields, mirrors esp_riscv_trace_desc.h
RVTS_OFF_CORE_COUNT = 28
RVTS_OFF_CAPTURE_REASON = 29
RVTS_CORE_DESC_SIZE = 36
RVTS_CORE_DESC = struct.Struct('<IIIIII' + 'B' * 12)
RVTS_REASON_EXPLICIT_STOP = 1
RVTS_REASON_PANIC = 2


class TraceCore:
    def __init__(self, desc):
        fields = RVTS_CORE_DESC.unpack(desc)
        self.desc = desc
        self.capacity = fields[1]
        self.core_id = fields[6]
        self.data = b''


class TraceFile:
    def __init__(self, path, partial=False):
        """ Reads an .esptrace file. With partial, a file read while OpenOCD writes it can end inside a record.
        """
        with open(path, 'rb') as f:
            blob = f.read()
        magic, version, hdr_size = ESPT_HDR.unpack_from(blob, 0)
        assert magic == ESPT_MAGIC, '%s: bad magic %r' % (path, magic)
        assert version in (ESPT_VERSION, ESPT_VERSION_STREAM), '%s: version %d' % (path, version)
        assert hdr_size == ESPT_HDR_SIZE, '%s: header size %d' % (path, hdr_size)
        root = blob[ESPT_OFF_SNAPSHOT:ESPT_OFF_SNAPSHOT + RVTS_DESC_SIZE]
        self.core_count = root[RVTS_OFF_CORE_COUNT]
        self.capture_reason = root[RVTS_OFF_CAPTURE_REASON]
        self.sha256 = blob[ESPT_OFF_SHA256:ESPT_OFF_SHA256 + SHA256_SIZE]
        self.version = version
        self.cores = {}
        self.end_status = None
        # EPOCH sequence numbers and bytes per core
        self.epochs = {}
        self.terminal = None
        self.after_terminal = 0

        pos = hdr_size
        while pos < len(blob):
            if partial and pos + REC_HDR.size > len(blob):
                break
            rec_type, core, _flags, length = REC_HDR.unpack_from(blob, pos)
            payload = blob[pos + REC_HDR.size:pos + REC_HDR.size + length]
            if partial and len(payload) < length:
                break
            assert len(payload) == length, '%s: truncated record at %d' % (path, pos)
            pos += REC_HDR.size + length
            if self.terminal is not None:
                self.after_terminal += 1
            if rec_type == REC_CORE_DESC:
                assert length == RVTS_CORE_DESC_SIZE, '%s: core descriptor size %d' % (path, length)
                self.cores[core] = TraceCore(payload)
            elif rec_type == REC_DATA:
                self.cores[core].data = payload
            elif rec_type == REC_END:
                self.end_status = struct.unpack('<I', payload)[0]
            elif rec_type == REC_EPOCH:
                self.epochs.setdefault(core, []).append((SEQ.unpack_from(payload)[0], payload[SEQ.size:]))
            elif rec_type == REC_TERMINAL:
                status, count = TERMINAL_HDR.unpack_from(payload)
                entries = list(TERMINAL_CORE.iter_unpack(payload[TERMINAL_HDR.size:]))
                assert len(entries) == count, '%s: TERMINAL count %d' % (path, count)
                self.terminal = (status, entries)
            else:
                raise AssertionError('%s: unknown record type %d' % (path, rec_type))


def core_mask(cores):
    return sum(1 << core for core in cores)


def stream_host_seqs(info):
    """ Returns the host last_read_seq and last_acked_seq of each streamed core from 'esp riscv_trace info'.
    """
    seqs = {}
    core_id = None
    for line in info.splitlines():
        m = re.match(r'\s*core (\d+):', line)
        if m:
            core_id = int(m.group(1))
        m = re.search(r'host last_read_seq (\d+), last_acked_seq (\d+)', line)
        if m:
            seqs[core_id] = (int(m.group(1)), int(m.group(2)))
    return seqs


########################################################################
#                         TESTS IMPLEMENTATION                         #
########################################################################
class RiscvTraceTestsImpl:
    """ Tests for OpenOCD control of the RISC-V trace encoder ("esp riscv_trace" commands).
    """
    def setUp(self):
        # Kept after the test so CI can upload the captures. Each run, including a retry, gets its own directory.
        trace_root = os.path.join(test_apps_dir, 'riscv_trace')
        os.makedirs(trace_root, exist_ok=True)
        self.trace_dir = tempfile.mkdtemp(prefix='%s.%s_' % (type(self).__name__, self._testMethodName),
                                          dir=trace_root)

    def tearDown(self):
        # Ends a capture that a failed test left running
        self.oocd.cmd_exec('esp riscv_trace stop')

    def trace_path(self, name):
        return os.path.join(self.trace_dir, name)

    def trace_cmd(self, cmd, expect=None):
        out = self.oocd.cmd_exec('esp riscv_trace %s' % cmd)
        get_logger().debug('riscv_trace %s:\n%s', cmd, out)
        if expect is not None:
            self.assertIn(expect, out)
        return out

    def check_trace_file(self, path, reason):
        trace = TraceFile(path)
        with open(self.test_app_cfg.build_app_elf_path(), 'rb') as elf:
            self.assertEqual(trace.sha256, hashlib.sha256(elf.read()).digest())
        self.assertEqual(trace.capture_reason, reason)
        self.assertEqual(trace.end_status, END_OK)
        self.assertEqual(sorted(trace.cores), list(range(self.CORES_NUM)))
        for core_id in range(self.CORES_NUM):
            core = trace.cores[core_id]
            self.assertEqual(core.core_id, core_id)
            self.assertEqual(len(core.data), core.capacity)
        return trace

    def check_stream_file(self, path, cores, status=TERMINAL_STOP, core_end=(RVOC_STATE_STOPPED, RVOC_ERR_NONE)):
        trace = TraceFile(path)
        with open(self.test_app_cfg.build_app_elf_path(), 'rb') as elf:
            self.assertEqual(trace.sha256, hashlib.sha256(elf.read()).digest())
        self.assertEqual(trace.version, ESPT_VERSION_STREAM)
        self.assertEqual(sorted(trace.cores), cores)
        self.assertEqual(sorted(trace.epochs), cores)
        # The file ends with the TERMINAL status, and each core's last_seq is its last EPOCH
        self.assertIsNotNone(trace.terminal)
        self.assertEqual(trace.after_terminal, 0)
        term_status, entries = trace.terminal
        self.assertEqual(term_status, status)
        self.assertEqual([entry[0] for entry in entries], cores)
        for core_id, state, error, last_seq in entries:
            epochs = trace.epochs[core_id]
            seqs = [seq for seq, _ in epochs]
            self.assertEqual(seqs, list(range(1, len(seqs) + 1)))
            self.assertEqual((state, error), core_end)
            self.assertEqual(last_seq, seqs[-1])
        return trace

    def test_riscv_trace_stream_start_stop(self):
        """
            This test checks OpenOCD stream-mode capture of the RISC-V trace encoder.
            1) Resume the target so the firmware can run the branchy workload.
            2) Stream every traced core, and on a dual-core target core 1 alone (-cores).
            3) Check that info reports streaming, and that while the capture runs OpenOCD has read and
               acknowledged more banks of each core than the core holds, and written them to the file.
            4) Stop the capture and check the .esptrace v2 file (ELF SHA, cores, EPOCH sequence,
               TERMINAL STOP last, each core's last_seq equal to its last EPOCH).
        """
        all_cores = list(range(self.CORES_NUM))
        runs = [all_cores]
        if self.CORES_NUM > 1:
            runs.append([self.CORES_NUM - 1])
        self.resume_exec()

        for cores in runs:
            mask = core_mask(cores)
            path = self.trace_path('stream_0x%x.esptrace' % mask)
            self.trace_cmd('start stream %s -cores 0x%x -duration 0' % (path, mask),
                           'stream capture started on cores 0x%x' % mask)
            self.alive_sleep(STREAM_WAIT_S)
            info = self.trace_cmd('info', 'OpenOCD capture: stream')
            self.assertEqual(info.count('state streaming'), len(cores))
            host_seqs = stream_host_seqs(info)
            self.assertEqual(sorted(host_seqs), cores)
            # A poll writes each bank it reads before it ends, so the file holds every bank info reports
            running = TraceFile(path, partial=True)
            for core_id, (read_seq, acked_seq) in host_seqs.items():
                # A core that OpenOCD does not poll stops publishing once both of its banks are full
                self.assertGreater(read_seq, RVOC_BANK_COUNT, 'core %d banks read' % core_id)
                self.assertEqual(acked_seq, read_seq, 'core %d banks acknowledged' % core_id)
                self.assertGreaterEqual(len(running.epochs.get(core_id, [])), read_seq,
                                        'core %d banks in the file' % core_id)
            self.trace_cmd('stop')
            self.assertNotIn('OpenOCD capture', self.trace_cmd('info'))
            self.check_stream_file(path, cores)

    def test_riscv_trace_stream_duration(self):
        """
            This test checks that a stream capture with a duration ends by itself.
            1) Resume the target so the firmware can run the branchy workload.
            2) Stream every traced core with -duration and a 1 ms -poll, and wait past the duration.
            3) Check that the capture ended, that the target runs and that stop has nothing to stop.
            4) Check the .esptrace v2 file as after a stop.
        """
        cores = list(range(self.CORES_NUM))
        path = self.trace_path('stream_duration.esptrace')
        self.resume_exec()

        self.trace_cmd('start stream %s -duration %d -poll 1' % (path, STREAM_DURATION_MS),
                       'stream capture started on cores 0x%x' % core_mask(cores))
        self.alive_sleep(STREAM_DURATION_MS / 1000 + STREAM_WAIT_S)
        self.assertNotIn('OpenOCD capture', self.trace_cmd('info'))
        for target in self.oocd.targets()[:self.CORES_NUM]:
            self.assertEqual(self.oocd.target_state(target), 'running')
        self.trace_cmd('stop', 'Nothing to stop')
        self.check_stream_file(path, cores)

    def test_riscv_trace_stream_reset_during_stop(self):
        """
            This test checks that a target reset right before the stop of a stream capture ends the
            stream with RESET.
            1) Resume the target so the firmware can run the branchy workload.
            2) Stream every traced core.
            3) Reset the cores with the debug module's ndmreset and stop the capture in the same Tcl
               command, so the halt of the stop, or a poll just before or after it, sees the reset.
            4) Check that the capture ended with the reset, that the stop did not call the firmware after
               the reset, and that the target runs.
            5) Check that the .esptrace v2 file ends with TERMINAL RESET, or TAG_MISMATCH when a poll read
               the descriptor before OpenOCD saw the reset, with unknown core states and each core's
               last_seq equal to its last EPOCH.
        """
        cores = list(range(self.CORES_NUM))
        path = self.trace_path('stream_reset.esptrace')
        self.resume_exec()

        self.trace_cmd('start stream %s' % path, 'stream capture started on cores 0x%x' % core_mask(cores))
        self.alive_sleep(STREAM_WAIT_S)
        out = self.oocd.cmd_exec(riscv_ndmreset_tcl() + '; esp riscv_trace stop')
        get_logger().debug('reset and stop:\n%s', out)
        # When the halt failed on the reset, the next target poll sees the reset, ends the stream and sets the
        # target state, so the end is not in this response
        self.alive_sleep(1)
        self.assertNotIn('Algorithm', out)
        self.assertNotIn('still streaming', out)
        for target in self.oocd.targets()[:self.CORES_NUM]:
            self.assertEqual(self.oocd.target_state(target), 'running')
        self.trace_cmd('stop', 'Nothing to stop')
        # On some chips the descriptor reads back other data during the reset, and a poll that reads it
        # before OpenOCD sees the reset ends the stream with TAG_MISMATCH
        trace = TraceFile(path)
        self.assertIsNotNone(trace.terminal)
        status = trace.terminal[0]
        self.assertIn(status, (TERMINAL_RESET, TERMINAL_TAG_MISMATCH))
        self.check_stream_file(path, cores, status, (TERMINAL_UNKNOWN, TERMINAL_UNKNOWN))

    def test_riscv_trace_loop_reset(self):
        """
            This test checks that a target reset during a loop capture drops the capture.
            1) Resume the target so the firmware can run the branchy workload.
            2) Start a loop capture on every traced core.
            3) Reset the cores with the debug module's ndmreset and wait until OpenOCD sees the reset.
            4) Check that the stop drops the capture without calling the firmware, that the target runs
               and that no file was written.
        """
        cores = list(range(self.CORES_NUM))
        path = self.trace_path('loop_reset.esptrace')
        self.resume_exec()

        self.trace_cmd('start loop %s' % path, 'loop capture started on cores 0x%x' % core_mask(cores))
        get_logger().debug('reset:\n%s', self.oocd.cmd_exec(riscv_ndmreset_tcl()))
        # The target polls see the reset
        self.alive_sleep(1)
        out = self.trace_cmd('stop', 'Target reset. RISC-V trace capture to %s was dropped.' % path)
        self.assertNotIn('Algorithm', out)
        for target in self.oocd.targets()[:self.CORES_NUM]:
            self.assertEqual(self.oocd.target_state(target), 'running')
        self.trace_cmd('stop', 'Nothing to stop')
        self.assertFalse(os.path.exists(path))

    def test_riscv_trace_loop_start_stop(self):
        """
            This test checks OpenOCD loop-mode capture of the RISC-V trace encoder
            (esp riscv_trace start/stop/dump/info).
            1) Resume the target so the firmware can run the branchy workload.
            2) Run 'esp riscv_trace info' and check that both descriptors are present,
               that start/stop is available and that core 0, traced in every config, is not
               reported as not traced.
            3) Check that start refuses cores the firmware does not trace, an unknown option,
               a repeated option, an option with no value, -poll for a loop capture and a zero -poll.
            4) Start a loop capture and check that info reports looping on every traced core.
            5) Check that a second start and a dump are refused while the capture runs.
            6) Stop the capture and check the .esptrace file (ELF SHA, reason, end status, and the
               full buffer of every core).
            7) Dump the same capture after the stop and check that the file matches the stop output.
            8) Check that stop with nothing running reports "Nothing to stop", and that refused
               commands did not create a file.
        """
        mask = core_mask(range(self.CORES_NUM))
        stop_file = self.trace_path('stop.esptrace')
        dump_file = self.trace_path('dump.esptrace')
        unused_file = self.trace_path('unused.esptrace')
        self.resume_exec()

        # Firmware reports both descriptors and allows OpenOCD control
        info = self.trace_cmd('info', '(RVOC) ABI 2')
        self.assertIn('(RVTS) ABI 1.0', info)
        self.assertIn('start/stop available', info)
        self.assertNotIn('core 0: not traced', info)

        # Start refuses cores the firmware does not trace
        untraced_mask = mask | (1 << self.CORES_NUM)
        self.trace_cmd('start loop %s -cores 0x%x' % (unused_file, untraced_mask), 'cores that are not traced')

        # Start refuses an unknown, a repeated and a value-less option, -poll for a loop capture and a zero -poll
        self.trace_cmd('start loop %s -size 1' % unused_file, "Unknown option '-size'")
        self.trace_cmd('start loop %s -duration 1 -duration 2' % unused_file,
                       "Option '-duration' is given more than once")
        self.trace_cmd('start loop %s -cores' % unused_file, "Option '-cores' needs a value")
        self.trace_cmd('start loop %s -poll 5' % unused_file, "Option '-poll' applies to a stream capture only")
        self.trace_cmd('start stream %s -poll 0' % unused_file, "Option '-poll' must be at least 1 ms")

        # Loop capture runs on every traced core
        self.trace_cmd('start loop %s' % stop_file, 'loop capture started on cores 0x%x' % mask)
        info = self.trace_cmd('info', 'OpenOCD capture: loop')
        self.assertEqual(info.count('state looping'), self.CORES_NUM)

        # A second start and a dump are refused while the capture runs
        self.trace_cmd('start loop %s' % unused_file, 'already running')
        self.trace_cmd('dump %s' % unused_file, 'Cannot dump: an OpenOCD capture to')

        # Stop writes the buffer of every core and ends the capture
        self.alive_sleep(WRAP_WAIT_S)
        self.trace_cmd('stop')
        stopped = self.check_trace_file(stop_file, RVTS_REASON_EXPLICIT_STOP)
        self.assertNotIn('OpenOCD capture', self.trace_cmd('info'))

        # Dump after the stop reads the same capture
        self.trace_cmd('dump %s' % dump_file)
        dumped = self.check_trace_file(dump_file, RVTS_REASON_EXPLICIT_STOP)
        for core_id in range(self.CORES_NUM):
            self.assertEqual(dumped.cores[core_id].desc, stopped.cores[core_id].desc)
            self.assertEqual(dumped.cores[core_id].data, stopped.cores[core_id].data)

        # Stop without a capture does nothing, and no refused command created a file
        self.trace_cmd('stop', 'Nothing to stop')
        self.assertFalse(os.path.exists(unused_file))


########################################################################
#              TESTS DEFINITION WITH SPECIAL TESTS                     #
########################################################################

class RiscvTraceTestAppTestsSingle(DebuggerGenericTestAppTests):
    """ Base class to run tests which use the RISC-V trace test app in single core mode
    """
    CORES_NUM = 1

    def __init__(self, methodName='runTest'):
        super(RiscvTraceTestAppTestsSingle, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'riscv_trace_single')
        self.test_app_cfg.build_dir = os.path.join('builds', 'riscv_trace_single')


class RiscvTraceTestAppTestsDual(DebuggerGenericTestAppTests):
    """ Base class to run tests which use the RISC-V trace test app in dual core mode
    """
    CORES_NUM = 2

    def __init__(self, methodName='runTest'):
        super(RiscvTraceTestAppTestsDual, self).__init__(methodName)
        self.test_app_cfg.bin_dir = os.path.join('output', 'riscv_trace_dual')
        self.test_app_cfg.build_dir = os.path.join('builds', 'riscv_trace_dual')


@idf_ver_min('latest')
@only_for_chip(RISCV_TRACE_CHIPS)
class RiscvTraceTestsSingle(RiscvTraceTestAppTestsSingle, RiscvTraceTestsImpl):
    """ Test cases in single core mode
    """

    def setUp(self):
        RiscvTraceTestAppTestsSingle.setUp(self)
        RiscvTraceTestsImpl.setUp(self)

    def tearDown(self):
        # Stops a leftover capture while the target still runs, before the base class halts it
        RiscvTraceTestsImpl.tearDown(self)
        RiscvTraceTestAppTestsSingle.tearDown(self)


@idf_ver_min('latest')
@only_for_chip(RISCV_TRACE_DUAL_CORE_CHIPS)
class RiscvTraceTestsDual(RiscvTraceTestAppTestsDual, RiscvTraceTestsImpl):
    """ Test cases in dual core mode
    """

    def setUp(self):
        RiscvTraceTestAppTestsDual.setUp(self)
        RiscvTraceTestsImpl.setUp(self)

    def tearDown(self):
        # Stops a leftover capture while the target still runs, before the base class halts it
        RiscvTraceTestsImpl.tearDown(self)
        RiscvTraceTestAppTestsDual.tearDown(self)
