"""Offline tests of the host driver against expectations read from the original TNC."""

import unittest
from contextlib import nullcontext, redirect_stderr
from io import StringIO
from itertools import product
from unittest.mock import call, patch

import loopback


class Port:
    """A byte stream with scripted input. It never interprets a command."""

    def __init__(self, incoming=b"", split=4096):
        self.input = bytearray(incoming)
        self.out = bytearray()
        self.split = split
        self.timeout = None

    def settimeout(self, timeout):
        self.timeout = timeout

    def sendall(self, part):
        self.out.extend(part)

    def recv(self, size):
        if not self.input and self.timeout == 0:
            raise BlockingIOError
        count = min(size, self.split)
        part = bytes(self.input[:count])
        del self.input[:count]
        return part


def scripted(control, data=b"", split=4096):
    host = loopback.Host(Port(control, split))
    host.data = Port(data, split)
    return host


VERSION = b"VERSION 1.2.3\r"
FRAMING = VERSION + b"BUFFER 0\r" + VERSION + b"WRONG\rBUFFER 0\r"


class Transcripts(unittest.TestCase):
    def test_pair_of_local_ports(self):
        host = scripted(VERSION + FRAMING)
        ports = [nullcontext(host.control), nullcontext(host.data)]
        with patch("loopback.socket.create_connection", side_effect=ports) as opened:
            with loopback.station(18300) as client:
                loopback.framing(client)
        self.assertEqual(opened.call_args_list, [
            call(("127.0.0.1", 18300), loopback.HOST_SECONDS),
            call(("127.0.0.1", 18301), loopback.HOST_SECONDS),
        ])
        self.assertEqual(host.control.out, (
            b"VERSION\r  ver\nsion  \r\nBUFFER\r" + b" " * 4089 + b"VERSION\r"
            + b" " * 4097 + b"VERSION\rBUFFER\r"
        ))
        self.assertEqual(host.data.out, b"")

    def test_data_waits_for_command_ownership(self):
        rejected = nullcontext(Port(b"WRONG\r"))
        with patch("loopback.socket.create_connection", return_value=rejected) as opened:
            with self.assertRaisesRegex(AssertionError, "WRONG"), loopback.station(18300):
                self.fail("Station admitted an invalid handshake")
        opened.assert_called_once_with(("127.0.0.1", 18300), loopback.HOST_SECONDS)

    def test_idle_transcript(self):
        refused = (b"UNKNOWN\rVERSION extra\rMYCALL\rMYCALL BAD!\rBW1000\rLISTEN maybe\r"
                   b"ACCEPT\rREJECT\rABORT\rDISCONNECT\rSENDMSG hello\rSENDFILE\r"
                   b"COMPRESSION other\rRETRIES -1\rCALLINT off\r")
        accepted = (b"MYCALL ALPHA-10\rBW500\rBW2750\rBW2300\rLISTEN OFF\r"
                    b"CHAT OFF\rCWID ON\rPUBLIC OFF\rP2P SESSION\rWINLINK\rIGNOREKISSDCD\r"
                    b"RETRIES 3\rCALLINT 10\rCOMPRESSION\rCOMPRESSION ON\rCOMPRESSION TEXT\r"
                    b"COMPRESSION FILES\rCOMPRESSION OFF\r")
        replies = b"WRONG\r" * refused.count(b"\r") + b"OK\r" * accepted.count(b"\r")
        for split in (1, 7, 4096):
            host = scripted(FRAMING + replies + VERSION, split=split)
            loopback.idle(host)
            self.assertTrue(host.control.out.endswith(refused + accepted + b"VERSION\r"))
            self.assertFalse(host.pending or host.control.input)

    def test_one_setup_has_one_end(self):
        ended = b"OK\rOK\rDISCONNECTED\r" + VERSION
        host = scripted(b"OK\r" + ended * 2, split=1)
        loopback.cancel(host)
        self.assertEqual(host.control.out, (
            b"MYCALL ALPHA\rCONNECT ALPHA BRAVO\rDISCONNECT\rVERSION\r"
            b"CONNECT ALPHA BRAVO\rABORT\rVERSION\r"
        ))
        duplicate = scripted(b"OK\rOK\rOK\rDISCONNECTED\rDISCONNECTED\r" + VERSION)
        with self.assertRaises(AssertionError):
            loopback.cancel(duplicate)
        with self.assertRaisesRegex(AssertionError, "Unexpected trailing command"):
            loopback.cancel(scripted(b"OK\r" + ended * 2 + b"DISCONNECTED\r"))

    def test_command_tail_of_a_queued_abort(self):
        connected = b"CONNECTED ALPHA BRAVO 500\r"
        start = b"OK\rOK\rOK\r" + connected + b"BUFFER 1\r"
        end = b"OK\rBUFFER 0\rDISCONNECTED\rBUFFER 0\r" + VERSION

        def run(tail, split):
            caller = scripted(start + end + tail, split=split)
            callee = scripted(b"OK\rOK\rOK\rPENDING\r" + connected)
            loopback.abort_queued(caller, callee, 500, False)

        # Coalesced with VERSION, split inside the next line, or still on the port.
        for split in (4096, len(start + end) + 3, 1):
            with self.subTest(split=split):
                run(b"IAMALIVE\rPTT OFF\r", split)
                with self.assertRaisesRegex(AssertionError, "Unexpected trailing command"):
                    run(b"DISCONNECTED\r", split)
                with self.assertRaisesRegex(AssertionError, "Unexpected trailing command"):
                    run(b"IAMALIVE\rBUFFER 0\r", split)
                with self.assertRaises(EOFError):
                    run(b"DISCON", split)

    def test_queued_abort_reports_reset_and_one_local_end(self):
        connected = b"CONNECTED ALPHA BRAVO 500\r"
        start = b"OK\rOK\rOK\r" + connected + b"BUFFER 1\r"
        response = b"OK\rPTT OFF\rBUFFER 0\rDISCONNECTED\r"
        fence = b"BUFFER 0\r" + VERSION

        def run(reply):
            caller = scripted(start + reply + fence, split=1)
            callee = scripted(b"OK\rOK\rOK\rPENDING\r" + connected)
            loopback.abort_queued(caller, callee, 500, False)
            self.assertEqual(caller.data.out, b"\x00")
            self.assertTrue(caller.control.out.endswith(b"ABORT\rBUFFER\rVERSION\r"))
            self.assertFalse(caller.pending or caller.control.input)

        run(response)
        for reply in (b"OK\rDISCONNECTED\r", b"BUFFER 0\rOK\rDISCONNECTED\r",
                      b"BUFFER 0\rDISCONNECTED\r", response + b"DISCONNECTED\r"):
            with self.subTest(reply=reply), self.assertRaisesRegex(AssertionError, "Expected"):
                run(reply)

    def test_listen_survives_a_host_abort(self):
        for width, ask in product((500, 2300, 2750), (False, True)):
            connected = f"CONNECTED ALPHA BRAVO {width}\r".encode("ascii")
            answered = b"PENDING\r" + connected
            offer = b"INCOMING ALPHA\rOK\r" if ask else b""
            ending = b"DISCONNECTED\rBUFFER 0\r" + VERSION
            # The peer detects loss later. The listener can key an owed Ident
            # separately, without sending another command from this host.
            lost = b"IAMALIVE\rDISCONNECTED\r" + VERSION
            aborted = b"OK\rDISCONNECTED\r" + (b"PTT ON\rPTT OFF\r" if ask else b"") + VERSION
            calls = b"OK\rOK\rOK\r" + connected + lost + b"OK\r" + connected + b"OK\r" + ending
            listens = b"OK\rOK\rOK\r" + offer + answered + aborted
            bw = f"BW{width}\r".encode("ascii")
            listen = b"LISTEN ASK\r" if ask else b"LISTEN ON\r"
            accept = b"ACCEPT\r" if ask else b""
            for split in (1, 4096):
                with self.subTest(width=width, ask=ask, split=split):
                    caller = scripted(calls, split=split)
                    callee = scripted(listens + offer + answered + ending, split=split)
                    loopback.listen_after_abort(caller, callee, width, ask)
                    self.assertEqual(callee.control.out, (
                        b"MYCALL BRAVO\r" + bw + listen + accept + b"ABORT\rVERSION\r"
                        + accept + b"BUFFER\rVERSION\r"
                    ))
                    self.assertEqual(caller.control.out, (
                        b"MYCALL ALPHA\r" + bw + b"CONNECT ALPHA BRAVO\rVERSION\r"
                        b"CONNECT ALPHA BRAVO\rDISCONNECT\rBUFFER\rVERSION\r"
                    ))
                    self.assertFalse(caller.data.out or callee.data.out)
            # The other policy's valid second transcript must fail here.
            changed = b"" if ask else b"INCOMING ALPHA\rOK\r"
            for wrong in (changed + answered, b"DISCONNECTED\r", b"WRONG\r"):
                with self.subTest(width=width, ask=ask, wrong=wrong), self.assertRaisesRegex(
                        AssertionError, "Expected"):
                    callee = scripted(listens + wrong + ending)
                    loopback.listen_after_abort(scripted(calls), callee, width, ask)

    def test_listen_scenario_uses_a_pair_only(self):
        args = ["loopback", "18300", "--listen-after-abort"]
        caller, callee = scripted(b""), scripted(b"")
        ports = [nullcontext(caller), nullcontext(callee)]
        pair = ["--peer", "18310"]
        with patch("loopback.station", side_effect=ports) as opened, \
                patch("loopback.listen_after_abort") as run:
            for other in ([], ["--cancel"], pair + ["--abort-queued"]):
                with patch("sys.argv", args + other), redirect_stderr(StringIO()), \
                        self.assertRaises(SystemExit) as error:
                    loopback.main()
                self.assertEqual(error.exception.code, 2)
            opened.assert_not_called()
            with patch("sys.argv", args + pair + ["--bandwidth", "500", "--ask"]):
                loopback.main()
            self.assertEqual(opened.call_args_list, [call(18300), call(18310)])
            run.assert_called_once_with(caller, callee, 500, True)

    def test_wrong_offer_or_call_identity(self):
        start = b"OK\rOK\rOK\r"
        accepted = b"INCOMING ALPHA\rOK\rPENDING\r"
        for reply in (b"INCOMING OTHER\r", accepted + b"CONNECTED BRAVO ALPHA 500\r",
                      accepted + b"CONNECTED ALPHA BRAVO 2300\r"):
            with self.subTest(reply=reply), self.assertRaisesRegex(AssertionError, "Expected"):
                loopback.connect(scripted(start), scripted(start + reply), 500, True)

    def test_short_and_binary_data_in_both_directions(self):
        for width, ask in ((2300, False), (500, True), (2750, False)):
            with self.subTest(width=width):
                self.exchange(width, ask)

    def exchange(self, width, ask):
        connected = f"CONNECTED ALPHA BRAVO {width}\r".encode("ascii")
        end = b"DISCONNECTED\rBUFFER 0\r" + VERSION
        caller = scripted(
            b"OK\rOK\rOK\rPTT ON\rPTT OFF\r" + connected
            + b"BUFFER 1\rBUFFER 0\rSN -1.5\rBUFFER 3\rBUFFER 0\rOK\r" + end,
            bytes(range(256)) * 16 + b"\rOK\r", split=17,
        )
        offer = b"INCOMING ALPHA\rOK\r" if ask else b""
        callee = scripted(
            b"OK\rOK\rOK\r" + offer + b"PENDING\r" + connected
            + b"BITRATE (0) 100 BPS\rBUFFER 4097\rIAMALIVE\rBUFFER 4097\rBUFFER 0\r"
            + b"BUFFER 0\r" + end, b"\x00\r\n\xff", split=1,
        )
        loopback.exchange(caller, callee, width, ask)
        self.assertEqual(caller.data.out, b"\x00\r\n\xff")
        self.assertEqual(callee.data.out, bytes(range(256)) * 16 + b"\rOK\r")
        self.assertIn(b"CONNECT ALPHA BRAVO\r", caller.control.out)
        self.assertIn(b"LISTEN ASK\rACCEPT\r" if ask else b"LISTEN ON\r", callee.control.out)
        for host in (caller, callee):
            self.assertFalse(host.pending or host.control.input or host.data.input)

    def test_rejects_a_mismatched_or_incomplete_reply(self):
        for reply in (b"WRONG\r", b"\nOK\r", b"\r", b"OK\n\r", b"DISCONNECTED\r"):
            with self.subTest(reply=reply), self.assertRaises(AssertionError):
                scripted(reply).expect(b"OK")
        with self.assertRaises(EOFError):
            scripted(b"OK").expect(b"OK")
        with self.assertRaises(AssertionError):
            scripted(b"A" * 4097 + b"\r").expect(b"OK")
        with self.assertRaises(TimeoutError):
            scripted(b"IAMALIVE\r").expect(b"OK", seconds=0)

    def test_rejects_false_drain_and_byte_loss(self):
        for reply in (b"BUFFER 0\r", b"BUFFER 2\rBUFFER 0\r", b"DISCONNECTED\r"):
            with self.subTest(reply=reply), self.assertRaises(AssertionError):
                scripted(reply).drained(1)
        with self.assertRaises(EOFError):
            scripted(b"", b"\x00").payload(b"\x00\xff")
        with self.assertRaises(AssertionError):
            scripted(b"", b"\xff\x00").payload(b"\x00\xff")
        with self.assertRaises(AssertionError):
            scripted(b"", b"\x00").check_tail()


if __name__ == "__main__":
    unittest.main()
