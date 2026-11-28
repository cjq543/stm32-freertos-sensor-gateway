#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32 IoT 数据接收与停等 ARQ 协议确认服务器
监听 TCP 8088 端口，解析温湿度、气体、MAX30102心率血氧并回传对应 Seq 的 ACK
"""

import socket
import struct
import datetime

HOST = "0.0.0.0"
PORT = 8088

FRAME_HEAD_1 = 0xAA
FRAME_HEAD_2 = 0x55
ACK_CODE     = 0x06

def get_local_ips():
    """获取本机所有可用局域网 IP"""
    ip_list = []
    try:
        hostname = socket.gethostname()
        for ip in socket.gethostbyname_ex(hostname)[2]:
            if not ip.startswith("127."):
                ip_list.append(ip)
    except Exception:
        pass
    return ip_list

last_seen_seq = -1

def handle_frame(client_socket, client_addr, data):
    """处理并解析接收到的数据帧"""
    global last_seen_seq
    if len(data) < 4:
        return

    # 检查是否为自定义 ARQ 二进制帧 (0xAA 0x55 开头)
    if data[0] == FRAME_HEAD_1 and data[1] == FRAME_HEAD_2:
        seq = data[2]
        payload_len = data[3]
        total_len = 4 + payload_len + 1

        if len(data) >= total_len:
            payload = data[4:4 + payload_len]
            recv_checksum = data[4 + payload_len]

            # 计算校验和
            calc_checksum = (seq + payload_len + sum(payload)) & 0xFF

            if calc_checksum == recv_checksum:
                # 校验成功，解析传感器数据 (Length = 8)
                if payload_len == 8:
                    temp = payload[0]
                    humi = payload[1]
                    gas_adc = (payload[2] << 8) | payload[3]
                    alarm = payload[4]
                    finger = payload[5]
                    hr = payload[6]
                    spo2 = payload[7]

                    is_retransmit = (seq == last_seen_seq)
                    last_seen_seq = seq

                    now_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
                    finger_str = "已佩戴" if finger else "脱手/未佩戴"
                    alarm_str  = "【超标报警!】" if alarm else "正常"
                    flag_str   = " [ARQ 自动重传帧]" if is_retransmit else ""

                    print(f"\n=======================================================")
                    print(f"[{now_str}] 收到来自 {client_addr[0]}:{client_addr[1]} 数据包{flag_str}")
                    print(f"  帧序号 (Seq) : {seq} (校验和: 0x{recv_checksum:02X} OK)")
                    print(f"  环境温湿度   : 温度 = {temp} ℃, 湿度 = {humi} %")
                    print(f"  空气质量     : {gas_adc} ADC  状态: {alarm_str}")
                    print(f"  MAX30102状态 : {finger_str}")
                    if finger and spo2 > 0:
                        print(f"  心率与血氧   : 心率 = {hr} BPM, 血氧 = {spo2} %")
                    else:
                        print(f"  心率与血氧   : 心率 = -- BPM, 血氧 = -- %")
                    print(f"=======================================================")

                    # 构造回复 ACK 数据帧:
                    # [0xAA, 0x55, Seq, Len=1, ACK_CODE(0x06), CheckSum]
                    ack_payload = bytes([ACK_CODE])
                    ack_checksum = (seq + 1 + ACK_CODE) & 0xFF
                    ack_packet = bytes([FRAME_HEAD_1, FRAME_HEAD_2, seq, 1, ACK_CODE, ack_checksum])

                    client_socket.sendall(ack_packet)
                    print(f"  -> 已回复 ACK [Seq: {seq}, 校验和: 0x{ack_checksum:02X}]")
            else:
                print(f"[!] 校验和错误: 接收 0x{recv_checksum:02X} != 计算 0x{calc_checksum:02X}")
    else:
        # 兼容打印普通字符串/JSON
        try:
            text = data.decode("utf-8", errors="ignore").strip()
            print(f"[{client_addr[0]}] 文本消息: {text}")
        except Exception:
            print(f"[{client_addr[0]}] 原始字节: {data.hex()}")

def main():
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
    print(f"[*] 服务器正在监听 0.0.0.0:{PORT}，等待 STM32 接入...")

    while True:
        try:
            client, addr = server.accept()
            print(f"\n[+] 客户端已连接: {addr[0]}:{addr[1]}")
            client.settimeout(60.0)

            while True:
                data = client.recv(1024)
                if not data:
                    print(f"[-] 客户端 {addr[0]} 已断开连接")
                    break
                handle_frame(client, addr, data)
        except socket.timeout:
            print(f"[-] 客户端通信超时")
        except ConnectionResetError:
            print(f"[-] 客户端连接被重置")
        except KeyboardInterrupt:
            print("\n[*] 服务器关闭退出")
            break
        except Exception as e:
            print(f"[!] 发生异常: {e}")
        finally:
            try:
                client.close()
            except Exception:
                pass

if __name__ == "__main__":
    main()
