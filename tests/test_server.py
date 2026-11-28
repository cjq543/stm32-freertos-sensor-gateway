#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offline unit & loopback tests for server/server.py
Covers:
  - Normal single frame & ACK verification
  - Split at every possible byte boundary (1..12)
  - Multiple consecutive frames in one recv()
  - Half-frame followed by complete frame(s)
  - Leading garbage bytes, invalid length, bad checksum resync
  - Duplicate frame still gets ACK while business handler runs once
  - Sequence number 255 -> 0 wraparound
  - Connection reconnect resets per-connection dedup state
  - Receive buffer upper bound protection
  - End-to-end TCP loopback socket test
"""

import os
import socket
import sys
import threading
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "server"))
import server as srv  # noqa: E402


def make_payload(temp=25, humi=50, gas=1234, alarm=0, finger=1, hr=72, spo2=98) -> bytes:
    return bytes([temp, humi, (gas >> 8) & 0xFF, gas & 0xFF, alarm, finger, hr, spo2])


class TestARQServer(unittest.TestCase):
    def test_single_frame_and_ack(self):
        session = srv.ARQConnectionSession()
        payload = make_payload(temp=26, humi=48, gas=1500, alarm=0, finger=1, hr=75, spo2=99)
        frame = srv.build_data_frame(seq=1, payload=payload)
        self.assertEqual(len(frame), 13)

        events = session.feed(frame)
        self.assertEqual(len(events), 1)
        ev = events[0]
        self.assertFalse(ev["is_duplicate"])
        self.assertEqual(ev["seq"], 1)
        self.assertEqual(ev["temp"], 26)
        self.assertEqual(ev["humi"], 48)
        self.assertEqual(ev["gas_adc"], 1500)
        self.assertEqual(ev["hr"], 75)
        self.assertEqual(ev["spo2"], 99)
        self.assertEqual(ev["ack"], srv.build_ack_packet(1))
        self.assertEqual(len(session.buf), 0)

    def test_split_at_every_possible_position(self):
        payload = make_payload(temp=24, humi=55, gas=900, hr=68, spo2=97)
        for split_pos in range(1, srv.DATA_FRAME_LEN):
            session = srv.ARQConnectionSession()
            seq = split_pos
            frame = srv.build_data_frame(seq=seq, payload=payload)
            part1, part2 = frame[:split_pos], frame[split_pos:]

            ev1 = session.feed(part1)
            self.assertEqual(ev1, [], f"unexpected frame before complete at split_pos={split_pos}")
            ev2 = session.feed(part2)
            self.assertEqual(len(ev2), 1, f"failed to reassemble at split_pos={split_pos}")
            self.assertEqual(ev2[0]["seq"], seq)
            self.assertEqual(ev2[0]["ack"], srv.build_ack_packet(seq))
            self.assertEqual(len(session.buf), 0)

    def test_multiple_consecutive_frames_in_one_recv(self):
        session = srv.ARQConnectionSession()
        f1 = srv.build_data_frame(1, make_payload(temp=21))
        f2 = srv.build_data_frame(2, make_payload(temp=22))
        f3 = srv.build_data_frame(3, make_payload(temp=23))

        events = session.feed(f1 + f2 + f3)
        self.assertEqual([e["seq"] for e in events], [1, 2, 3])
        self.assertEqual([e["temp"] for e in events], [21, 22, 23])
        self.assertTrue(all(not e["is_duplicate"] for e in events))
        self.assertEqual(len(session.buf), 0)

    def test_half_frame_followed_by_full_frame(self):
        session = srv.ARQConnectionSession()
        f1 = srv.build_data_frame(10, make_payload(temp=20))
        f2 = srv.build_data_frame(11, make_payload(temp=21))

        # Send first 5 bytes of f1, then remaining 8 bytes of f1 + full f2
        self.assertEqual(session.feed(f1[:5]), [])
        events = session.feed(f1[5:] + f2)
        self.assertEqual([e["seq"] for e in events], [10, 11])
        self.assertEqual(len(session.buf), 0)

    def test_garbage_bad_length_and_bad_checksum_recovery(self):
        session = srv.ARQConnectionSession()
        good1 = srv.build_data_frame(5, make_payload(temp=25))
        good2 = srv.build_data_frame(6, make_payload(temp=26))

        # Leading garbage including stray 0xAA, invalid length frame (len=3), bad checksum frame
        leading_garbage = b"\x00\x11\xAA\x99\xFF"
        bad_len_frame = bytes([0xAA, 0x55, 4, 3, 1, 2, 3, 0x00])
        bad_cksum_frame = bytearray(srv.build_data_frame(4, make_payload(temp=99)))
        bad_cksum_frame[-1] ^= 0xFF

        stream = leading_garbage + bad_len_frame + bytes(bad_cksum_frame) + good1 + b"\xAA" + good2
        events = session.feed(stream)
        self.assertEqual([e["seq"] for e in events], [5, 6])
        self.assertGreaterEqual(session.bad_length_count, 1)
        self.assertGreaterEqual(session.bad_checksum_count, 1)

    def test_duplicate_frame_gets_ack_and_single_business_processing(self):
        session = srv.ARQConnectionSession()
        f = srv.build_data_frame(42, make_payload(temp=27))
        processed = []

        for _ in range(3):
            for ev in session.feed(f):
                self.assertEqual(ev["ack"], srv.build_ack_packet(42))
                if not ev["is_duplicate"]:
                    processed.append(ev["seq"])

        self.assertEqual(processed, [42])
        self.assertEqual(session.frames_accepted, 1)
        self.assertEqual(session.frames_duplicate, 2)

    def test_seq_wraparound_255_to_0_and_reconnect_reset(self):
        s1 = srv.ARQConnectionSession()
        ev255 = s1.feed(srv.build_data_frame(255, make_payload(temp=25)))
        ev0 = s1.feed(srv.build_data_frame(0, make_payload(temp=26)))
        ev0_dup = s1.feed(srv.build_data_frame(0, make_payload(temp=26)))

        self.assertEqual(len(ev255), 1)
        self.assertFalse(ev255[0]["is_duplicate"])
        self.assertEqual(len(ev0), 1)
        self.assertFalse(ev0[0]["is_duplicate"])
        self.assertEqual(len(ev0_dup), 1)
        self.assertTrue(ev0_dup[0]["is_duplicate"])

        # Reconnect: fresh session accepts seq=0 as a new frame
        s2 = srv.ARQConnectionSession()
        ev_reconn = s2.feed(srv.build_data_frame(0, make_payload(temp=26)))
        self.assertEqual(len(ev_reconn), 1)
        self.assertFalse(ev_reconn[0]["is_duplicate"])

    def test_buffer_limit_protection(self):
        session = srv.ARQConnectionSession(max_buffer_size=64)
        session.feed(b"\x01" * 200)
        self.assertLessEqual(len(session.buf), 64)
        self.assertGreater(session.buffer_overflow_drops, 0)

        # Still recovers on next valid frame
        ev = session.feed(srv.build_data_frame(7, make_payload(temp=28)))
        self.assertEqual(len(ev), 1)
        self.assertEqual(ev[0]["seq"], 7)

    def test_loopback_tcp_socket_end_to_end(self):
        processed_seqs = []
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
        listener.listen(1)

        def server_worker():
            conn, addr = listener.accept()
            with conn:
                srv.handle_connection(conn, addr, on_new_frame=lambda ev, a: processed_seqs.append(ev["seq"]))

        t = threading.Thread(target=server_worker, daemon=True)
        t.start()

        with socket.create_connection(("127.0.0.1", port), timeout=3.0) as cli:
            f1 = srv.build_data_frame(1, make_payload(temp=25))
            f2 = srv.build_data_frame(2, make_payload(temp=26))
            # Send f1 split + f1 duplicate + f2 glued
            cli.sendall(f1[:4])
            cli.sendall(f1[4:] + f1 + f2)
            # Expect 3 ACKs (seq 1, seq 1 dup, seq 2) = 18 bytes
            acks = b""
            while len(acks) < 18:
                chunk = cli.recv(64)
                if not chunk:
                    break
                acks += chunk

        t.join(timeout=3.0)
        listener.close()

        expected_acks = srv.build_ack_packet(1) + srv.build_ack_packet(1) + srv.build_ack_packet(2)
        self.assertEqual(acks, expected_acks)
        self.assertEqual(processed_seqs, [1, 2])


if __name__ == "__main__":
    unittest.main(verbosity=2)
