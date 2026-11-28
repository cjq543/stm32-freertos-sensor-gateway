#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32 IoT 数据接收与停等 ARQ 协议确认服务器
监听 TCP 8088 端口，按连接维护独立流式缓冲区，支持半帧拼接、多帧连续解析、
杂字节/错误长度/校验错误重同步、按连接去重（含 255->0 回绕）以及 ACK 应答。
"""

import datetime
import socket
from typing import Callable, Dict, List, Optional

HOST = "0.0.0.0"
PORT = 8088

FRAME_HEAD = b"\xAA\x55"
FRAME_HEAD_1 = 0xAA
FRAME_HEAD_2 = 0x55
EXPECTED_PAYLOAD_LEN = 8
DATA_FRAME_LEN = 4 + EXPECTED_PAYLOAD_LEN + 1  # 13 字节
ACK_CODE = 0x06
DEFAULT_MAX_BUFFER_SIZE = 4096


def calc_checksum(seq: int, payload_len: int, payload: bytes) -> int:
    """计算协议校验和: (Seq + Length + sum(Payload)) & 0xFF"""
    return (seq + payload_len + sum(payload)) & 0xFF


def build_ack_packet(seq: int) -> bytes:
    """构造 6 字节 ACK 帧: AA 55 | Seq | Length=1 | ACK=06 | Checksum"""
    seq_u8 = seq & 0xFF
    cksum = (seq_u8 + 1 + ACK_CODE) & 0xFF
    return bytes([FRAME_HEAD_1, FRAME_HEAD_2, seq_u8, 1, ACK_CODE, cksum])


def build_data_frame(seq: int, payload: bytes) -> bytes:
    """构造 13 字节传感器数据帧（便于离线测试与回放）"""
    if len(payload) != EXPECTED_PAYLOAD_LEN:
        raise ValueError(f"payload length must be {EXPECTED_PAYLOAD_LEN}, got {len(payload)}")
    seq_u8 = seq & 0xFF
    cksum = calc_checksum(seq_u8, EXPECTED_PAYLOAD_LEN, payload)
    return bytes([FRAME_HEAD_1, FRAME_HEAD_2, seq_u8, EXPECTED_PAYLOAD_LEN]) + payload + bytes([cksum])


class ARQConnectionSession:
    """
    单条 TCP 连接的流式帧解析与去重会话。
    每个连接独立实例化，连接重建时自动重置缓冲区与去重状态。
    """

    def __init__(self, max_buffer_size: int = DEFAULT_MAX_BUFFER_SIZE) -> None:
        self.max_buffer_size = max(DATA_FRAME_LEN, int(max_buffer_size))
        self.buf = bytearray()
        self.last_seq: Optional[int] = None

        # 诊断统计计数
        self.frames_accepted = 0
        self.frames_duplicate = 0
        self.bad_length_count = 0
        self.bad_checksum_count = 0
        self.resync_bytes_dropped = 0
        self.buffer_overflow_drops = 0

    def feed(self, chunk: bytes) -> List[Dict]:
        """
        向当前连接缓冲区喂入新收到的字节块，循环解析所有完整有效帧。
        未收齐的尾部保留在 self.buf 中等待下一次 recv()。
        返回事件列表，每条事件包含解析后的字段、is_duplicate 标志及应回复的 ack 字节串。
        """
        if not chunk:
            return []

        self.buf.extend(chunk)
        if len(self.buf) > self.max_buffer_size:
            overflow = len(self.buf) - self.max_buffer_size
            del self.buf[:overflow]
            self.buffer_overflow_drops += overflow

        events: List[Dict] = []

        while len(self.buf) >= 2:
            head_idx = self.buf.find(FRAME_HEAD)
            if head_idx == -1:
                # 保留末尾可能作为下一帧起始的 0xAA，丢弃其余杂字节
                if self.buf[-1] == FRAME_HEAD_1:
                    drop_n = len(self.buf) - 1
                    if drop_n > 0:
                        del self.buf[:drop_n]
                        self.resync_bytes_dropped += drop_n
                else:
                    self.resync_bytes_dropped += len(self.buf)
                    self.buf.clear()
                break

            if head_idx > 0:
                del self.buf[:head_idx]
                self.resync_bytes_dropped += head_idx

            # 此时 self.buf[0:2] == b"\xAA\x55"
            if len(self.buf) < 4:
                # 半帧：等待 Seq 和 Length
                break

            seq = self.buf[2]
            payload_len = self.buf[3]

            # 校验长度字段：当前协议固定 Length = 8
            if payload_len != EXPECTED_PAYLOAD_LEN:
                self.bad_length_count += 1
                del self.buf[:1]  # 滑过 1 字节继续查找后续真实帧头
                self.resync_bytes_dropped += 1
                continue

            frame_len = 4 + payload_len + 1
            if len(self.buf) < frame_len:
                # 半帧：尾部数据尚未收齐，保留等待下次 recv
                break

            payload = bytes(self.buf[4:4 + payload_len])
            recv_checksum = self.buf[4 + payload_len]
            expected_checksum = calc_checksum(seq, payload_len, payload)

            if recv_checksum != expected_checksum:
                self.bad_checksum_count += 1
                del self.buf[:1]  # 滑过 1 字节重新同步，避免误丢后续真实帧
                self.resync_bytes_dropped += 1
                continue

            # 完整有效帧：消费全部 13 字节
            del self.buf[:frame_len]

            is_duplicate = (self.last_seq is not None and seq == self.last_seq)
            if is_duplicate:
                self.frames_duplicate += 1
            else:
                self.last_seq = seq
                self.frames_accepted += 1

            temp = payload[0]
            humi = payload[1]
            gas_adc = (payload[2] << 8) | payload[3]
            alarm = payload[4]
            finger = payload[5]
            hr = payload[6]
            spo2 = payload[7]

            events.append({
                "seq": seq,
                "checksum": recv_checksum,
                "payload": payload,
                "temp": temp,
                "humi": humi,
                "gas_adc": gas_adc,
                "alarm": alarm,
                "finger": finger,
                "hr": hr,
                "spo2": spo2,
                "is_duplicate": is_duplicate,
                "ack": build_ack_packet(seq),
            })

        return events


def get_local_ips() -> List[str]:
    """获取本机所有可用局域网 IP"""
    ip_list: List[str] = []
    try:
        hostname = socket.gethostname()
        for ip in socket.gethostbyname_ex(hostname)[2]:
            if not ip.startswith("127."):
                ip_list.append(ip)
    except Exception:
        pass
    return ip_list


def default_business_handler(event: Dict, client_addr) -> None:
    """业务处理回调：仅对非重复的有效新帧执行一次"""
    now_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    finger_str = "已佩戴" if event["finger"] else "脱手/未佩戴"
    alarm_str = "【超标报警!】" if event["alarm"] else "正常"

    print("\n=======================================================")
    print(f"[{now_str}] 收到来自 {client_addr[0]}:{client_addr[1]} 新数据包")
    print(f"  帧序号 (Seq) : {event['seq']} (校验和: 0x{event['checksum']:02X} OK)")
    print(f"  环境温湿度   : 温度 = {event['temp']} ℃, 湿度 = {event['humi']} %")
    print(f"  空气质量     : {event['gas_adc']} ADC  状态: {alarm_str}")
    print(f"  MAX30102状态 : {finger_str}")
    if event["finger"] and event["spo2"] > 0:
        print(f"  心率与血氧   : 心率 = {event['hr']} BPM, 血氧 = {event['spo2']} %")
    else:
        print("  心率与血氧   : 心率 = -- BPM, 血氧 = -- %")
    print("=======================================================")


def handle_connection(
    client_socket: socket.socket,
    client_addr,
    on_new_frame: Optional[Callable[[Dict, tuple], None]] = None,
) -> ARQConnectionSession:
    """处理单条客户端连接：独立缓冲区 + 独立去重状态"""
    session = ARQConnectionSession()
    handler = on_new_frame or default_business_handler

    while True:
        data = client_socket.recv(1024)
        if not data:
            print(f"[-] 客户端 {client_addr[0]}:{client_addr[1]} 已断开连接")
            break

        events = session.feed(data)
        for ev in events:
            if ev["is_duplicate"]:
                print(
                    f"[DUP] 收到重复重传帧 Seq={ev['seq']} (来自 {client_addr[0]}:{client_addr[1]})，"
                    f"跳过重复业务处理并补发 ACK"
                )
            else:
                handler(ev, client_addr)

            # 无论是新帧还是有效重传帧，均回复对应 Seq 的 ACK
            client_socket.sendall(ev["ack"])
            print(f"  -> 已回复 ACK [Seq: {ev['seq']}, 校验和: 0x{ev['ack'][5]:02X}]")

    return session


def main() -> None:
    ips = get_local_ips()
    print("=" * 60)
    print("      STM32 IoT & MAX30102 TCP 数据接收与 ARQ 确认服务器")
    print("=" * 60)
    print(f"本地监听端口 : {PORT}")
    print("可用的本机局域网 IP (请核对填入 STM32 main.c 中的 SERVER_IP):")
    for ip in ips:
        print(f"  -> {ip}")
    print("-" * 60)

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

    try:
        server.bind((HOST, PORT))
    except Exception as e:
        print(f"绑定端口 {PORT} 失败: {e}")
        return

    server.listen(5)
    print(f"[*] 服务器正在监听 {HOST}:{PORT}，等待 STM32 接入...")

    while True:
        client = None
        try:
            client, addr = server.accept()
            print(f"\n[+] 客户端已连接: {addr[0]}:{addr[1]}")
            client.settimeout(60.0)
            handle_connection(client, addr)
        except socket.timeout:
            print("[-] 客户端通信超时")
        except ConnectionResetError:
            print("[-] 客户端连接被重置")
        except KeyboardInterrupt:
            print("\n[*] 服务器关闭退出")
            break
        except Exception as e:
            print(f"[!] 发生异常: {e}")
        finally:
            if client is not None:
                try:
                    client.close()
                except Exception:
                    pass


if __name__ == "__main__":
    main()
