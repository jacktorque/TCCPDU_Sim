#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UDP 멀티캐스트 Door Gender 시뮬레이터
TREN Frame 프로토콜을 사용하여 TCCPDU_SDR 요청을 수신하고 TCCPDU_SDA 응답을 전송합니다.
"""

import socket
import struct
import threading
import time
from enum import IntEnum
from typing import Optional, Tuple
from dataclasses import dataclass


class DoorState(IntEnum):
    """문 상태 열거형"""
    CLOSED = 0x00      # 닫힘
    OPENING = 0x01     # 열리는 중
    OPEN = 0x02        # 열림
    CLOSING = 0x01     # 닫히는 중


class FaultFlag(IntEnum):
    """장애 플래그 비트 정의"""
    ENCF = 0x01   # Bit 1
    HALF = 0x02   # Bit 2
    OVC = 0x04    # Bit 3
    DOSF = 0x08   # Bit 4
    DCSF = 0x10   # Bit 5
    CF = 0x40     # Bit 6 (Close Fail)
    OF = 0x80     # Bit 7 (Open Fail)


@dataclass
class DoorStatus:
    """문 상태 정보"""
    state: DoorState = DoorState.CLOSED
    obstacle_detected: bool = False
    fault_flags: int = 0x00
    
    def get_open_status(self) -> int:
        """문 열림 상태 바이트 반환"""
        if self.state == DoorState.OPENING:
            return 0x01
        elif self.state == DoorState.OPEN:
            return 0x02
        return 0x00
    
    def get_close_status(self) -> int:
        """문 닫힘 상태 바이트 반환"""
        if self.state == DoorState.CLOSING:
            return 0x01
        elif self.state == DoorState.CLOSED:
            return 0x02
        return 0x00


class TRENFrame:
    """TREN Frame 프로토콜 래퍼 클래스"""
    
    @staticmethod
    def parse(data: bytes) -> Optional[Tuple[int, int, str, bytes]]:
        """
        TREN Frame 파싱
        Returns: (sub_id, name, payload) 또는 None (파싱 실패 시)
        """
        if len(data) < 4:
            return None
        
        # ID (2 bytes, Big Endian)
        frame_id = struct.unpack('>H', data[0:2])[0]
        if frame_id != 0x0000:
            return None
        
        # SUB-ID (1 byte)
        sub_id = data[2]
        
        # Name Length (1 byte)
        name_len = data[3]
        
        if len(data) < 4 + name_len:
            return None
        
        # Name (Variable)
        name = data[4:4+name_len].decode('ascii', errors='ignore')
        
        # Data (나머지)
        payload = data[4+name_len:]
        
        return (sub_id, name, payload)
    
    @staticmethod
    def build(sub_id: int, name: str, payload: bytes) -> bytes:
        """
        TREN Frame 생성
        Args:
            sub_id: SUB-ID 바이트 (0xFF = 브로드캐스트)
            name: Name 문자열 (예: "TCCPDU_SDA")
            payload: 데이터 페이로드 (16 bytes)
        Returns: 완성된 TREN Frame 바이트열
        """
        # ID (2 bytes, Big Endian) - 항상 0x0000
        frame_id = struct.pack('>H', 0x0000)
        
        # SUB-ID (1 byte)
        sub_id_byte = struct.pack('B', sub_id)
        
        # Name Length (1 byte)
        name_bytes = name.encode('ascii')
        name_len = struct.pack('B', len(name_bytes))
        
        # Name (Variable)
        name_data = name_bytes
        
        # 전체 프레임 조립
        frame = frame_id + sub_id_byte + name_len + name_data + payload
        
        return frame


class DoorGenderSimulator:
    """Door Gender 시뮬레이터 메인 클래스"""
    
    def __init__(self, multicast_group: str = "224.0.0.55", port: int = 50001, sub_id: int = 0xFF):
        """
        시뮬레이터 초기화
        Args:
            multicast_group: 멀티캐스트 그룹 IP 주소
            port: UDP 포트 번호
            sub_id: SUB-ID 값 (기본값: 0xFF = 브로드캐스트)
        """
        self.multicast_group = multicast_group
        self.port = port
        self.sub_id = sub_id
        self.socket: Optional[socket.socket] = None
        self.status = DoorStatus()
        self.running = False
        self.auto_mode = False
        self.seq_cnt = 0
        
        # 상태 전이를 위한 스레드
        self.state_transition_thread: Optional[threading.Thread] = None
        self.state_transition_lock = threading.Lock()
    
    def setup_socket(self) -> bool:
        """UDP 멀티캐스트 소켓 설정"""
        try:
            # UDP 소켓 생성
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            
            # SO_REUSEADDR 설정 (포트 충돌 방지)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            
            # 멀티캐스트 TTL 설정 (2 이상)
            ttl = struct.pack('b', 2)
            self.socket.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, ttl)
            
            # INADDR_ANY (0.0.0.0)에 바인딩
            self.socket.bind(('0.0.0.0', self.port))
            
            # 멀티캐스트 그룹 조인
            group = socket.inet_aton(self.multicast_group)
            mreq = struct.pack('4sL', group, socket.INADDR_ANY)
            self.socket.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            
            # 소켓 타임아웃 설정 (논블로킹이 아닌 타임아웃 방식)
            self.socket.settimeout(1.0)
            
            print(f"[소켓] 멀티캐스트 그룹 {self.multicast_group}:{self.port}에 바인딩 완료")
            return True
            
        except Exception as e:
            print(f"[오류] 소켓 설정 실패: {e}")
            return False
    
    def parse_tccpdu_sdr(self, payload: bytes) -> Optional[dict]:
        """
        TCCPDU_SDR 요청 파싱 (16 bytes)
        Returns: 파싱된 데이터 딕셔너리 또는 None
        """
        if len(payload) < 16:
            return None
        
        parsed = {
            'fid': payload[0],
            'datetime': payload[1:7],  # BCD 형식 날짜/시간
            'seq_cnt': struct.unpack('>H', payload[7:9])[0],  # Big Endian Word
            'train_no': payload[9:12],
            'door_open_cmd': payload[12],
            'door_close_cmd': payload[13],
        }
        
        return parsed
    
    def build_tccpdu_sda(self, seq_cnt: int) -> bytes:
        """
        TCCPDU_SDA 응답 생성 (16 bytes)
        Args:
            seq_cnt: 요청에서 받은 SEQ_CNT 값 (에코)
        Returns: 16바이트 페이로드
        """
        payload = bytearray(16)
        
        # Byte 0: F_ID (고정값 0x30)
        payload[0] = 0x30
        
        # Byte 1-2: SEQ_CNT (에코)
        payload[1:3] = struct.pack('>H', seq_cnt)
        
        # Byte 3-4: VER (고정값 0x1000 = v10.00)
        payload[3:5] = struct.pack('>H', 0x1000)
        
        # Byte 5: Reserved
        payload[5] = 0x00
        
        # Byte 6: Fault Flags
        payload[6] = self.status.fault_flags
        
        # Byte 7: Door Open Status
        payload[7] = self.status.get_open_status()
        
        # Byte 8: Door Close Status
        payload[8] = self.status.get_close_status()
        
        # Byte 9: Obstacle Detection
        payload[9] = 0x01 if self.status.obstacle_detected else 0x00
        
        # Byte 10-15: Reserved
        payload[10:16] = b'\x00' * 6
        
        return bytes(payload)
    
    def handle_request(self, data: bytes, addr: Tuple[str, int]):
        """수신된 요청 처리"""
        # TREN Frame 파싱
        parsed = TRENFrame.parse(data)
        if parsed is None:
            print(f"[경고] 잘못된 TREN Frame 수신 (from {addr[0]}:{addr[1]})")
            self.print_hex_dump(data, "수신")
            return
        
        sub_id, name, payload = parsed
        
        # TCCPDU_SDR 요청인지 확인
        if name != "TCCPDU_SDR":
            print(f"[정보] 알 수 없는 Name 수신: {name}")
            return
        
        # 페이로드 파싱
        request_data = self.parse_tccpdu_sdr(payload)
        if request_data is None:
            print(f"[경고] 잘못된 TCCPDU_SDR 페이로드")
            return
        
        # 요청 정보 출력
        print(f"\n[요청 수신] {addr[0]}:{addr[1]}")
        print(f"  SUB-ID: 0x{sub_id:02X}")
        print(f"  FID: 0x{request_data['fid']:02X}")
        print(f"  SEQ_CNT: {request_data['seq_cnt']}")
        print(f"  열림 명령: 0x{request_data['door_open_cmd']:02X}")
        print(f"  닫힘 명령: 0x{request_data['door_close_cmd']:02X}")
        
        # 자동 모드에서 명령 처리
        if self.auto_mode:
            if request_data['door_open_cmd'] == 0x01:
                self.command_open_door()
            elif request_data['door_close_cmd'] == 0x01:
                self.command_close_door()
        
        # 응답 생성 및 전송
        response_payload = self.build_tccpdu_sda(request_data['seq_cnt'])
        response_frame = TRENFrame.build(self.sub_id, "TCCPDU_SDA", response_payload)
        
        try:
            self.socket.sendto(response_frame, (self.multicast_group, self.port))
            print(f"[응답 전송] 멀티캐스트 그룹으로 전송 완료")
            self.print_hex_dump(response_frame, "전송")
        except Exception as e:
            print(f"[오류] 응답 전송 실패: {e}")
    
    def print_hex_dump(self, data: bytes, direction: str):
        """패킷 헥스 덤프 출력 (Wireshark 스타일)"""
        print(f"\n[{direction}] 패킷 덤프 ({len(data)} bytes):")
        for i in range(0, len(data), 16):
            hex_part = ' '.join(f'{b:02X}' for b in data[i:i+16])
            ascii_part = ''.join(chr(b) if 32 <= b < 127 else '.' for b in data[i:i+16])
            print(f"  {i:04X}: {hex_part:<48} {ascii_part}")
    
    def command_open_door(self):
        """문 열기 명령"""
        with self.state_transition_lock:
            if self.status.state == DoorState.CLOSED:
                print("[상태] 문 열기 시작...")
                self.status.state = DoorState.OPENING
                self.start_state_transition(DoorState.OPEN, delay=2.0)
            elif self.status.state == DoorState.CLOSING:
                print("[상태] 닫히는 중이었으나 열기 명령 수신 - 열기로 전환")
                self.status.state = DoorState.OPENING
                self.start_state_transition(DoorState.OPEN, delay=2.0)
    
    def command_close_door(self):
        """문 닫기 명령"""
        with self.state_transition_lock:
            if self.status.state == DoorState.OPEN:
                print("[상태] 문 닫기 시작...")
                self.status.state = DoorState.CLOSING
                self.start_state_transition(DoorState.CLOSED, delay=2.0)
            elif self.status.state == DoorState.OPENING:
                print("[상태] 열리는 중이었으나 닫기 명령 수신 - 닫기로 전환")
                self.status.state = DoorState.CLOSING
                self.start_state_transition(DoorState.CLOSED, delay=2.0)
    
    def start_state_transition(self, target_state: DoorState, delay: float = 2.0):
        """상태 전이 시작 (지연 후 목표 상태로 변경)"""
        def transition():
            time.sleep(delay)
            with self.state_transition_lock:
                self.status.state = target_state
                state_name = {DoorState.OPEN: "열림", DoorState.CLOSED: "닫힘"}[target_state]
                print(f"[상태] 문 {state_name} 완료")
        
        thread = threading.Thread(target=transition, daemon=True)
        thread.start()
    
    def toggle_fault(self):
        """장애 플래그 토글 (순환)"""
        faults = [
            (FaultFlag.OF, "열림 실패"),
            (FaultFlag.CF, "닫힘 실패"),
            (FaultFlag.DCSF, "닫힘 센서 실패"),
            (FaultFlag.DOSF, "열림 센서 실패"),
            (FaultFlag.OVC, "과전류"),
            (FaultFlag.HALF, "반열림"),
            (FaultFlag.ENCF, "인코더 실패"),
        ]
        
        # 현재 장애가 있으면 제거, 없으면 첫 번째 장애 추가
        if self.status.fault_flags == 0:
            self.status.fault_flags = FaultFlag.OF.value
            print(f"[장애] {faults[0][1]} 설정")
        else:
            # 현재 장애 찾기
            current_idx = -1
            for idx, (flag, _) in enumerate(faults):
                if self.status.fault_flags & flag.value:
                    current_idx = idx
                    break
            
            # 현재 장애 제거
            self.status.fault_flags &= ~faults[current_idx][0].value
            
            # 다음 장애 설정 (순환)
            next_idx = (current_idx + 1) % len(faults)
            self.status.fault_flags |= faults[next_idx][0].value
            print(f"[장애] {faults[next_idx][1]} 설정")
        
        print(f"[장애] 현재 플래그: 0x{self.status.fault_flags:02X}")
    
    def toggle_obstacle(self):
        """장애물 감지 토글"""
        self.status.obstacle_detected = not self.status.obstacle_detected
        status = "감지됨" if self.status.obstacle_detected else "없음"
        print(f"[장애물] {status}")
    
    def toggle_auto_mode(self):
        """자동 모드 토글"""
        self.auto_mode = not self.auto_mode
        status = "활성화" if self.auto_mode else "비활성화"
        print(f"[자동 모드] {status}")
    
    def print_status(self):
        """현재 상태 출력"""
        state_names = {
            DoorState.CLOSED: "닫힘",
            DoorState.OPENING: "열리는 중",
            DoorState.OPEN: "열림",
            DoorState.CLOSING: "닫히는 중",
        }
        
        print("\n=== 현재 상태 ===")
        print(f"문 상태: {state_names[self.status.state]}")
        print(f"장애물 감지: {'예' if self.status.obstacle_detected else '아니오'}")
        print(f"장애 플래그: 0x{self.status.fault_flags:02X}")
        print(f"자동 모드: {'활성화' if self.auto_mode else '비활성화'}")
        print("===============\n")
    
    def run_receiver(self):
        """수신 루프 실행"""
        print("[수신기] 시작됨")
        while self.running:
            try:
                data, addr = self.socket.recvfrom(4096)
                self.handle_request(data, addr)
            except socket.timeout:
                continue
            except Exception as e:
                if self.running:
                    print(f"[오류] 수신 중 예외 발생: {e}")
    
    def run_cli(self):
        """CLI 인터페이스 실행"""
        print("\n=== Door Gender 시뮬레이터 CLI ===")
        print("명령어:")
        print("  [o] 문 열기")
        print("  [c] 문 닫기")
        print("  [f] 장애 토글")
        print("  [b] 장애물 토글")
        print("  [a] 자동 모드 토글")
        print("  [s] 상태 출력")
        print("  [q] 종료")
        print("==============================\n")
        
        while self.running:
            try:
                cmd = input("명령어 입력: ").strip().lower()
                
                if cmd == 'q':
                    print("[종료] 시뮬레이터 종료 중...")
                    self.running = False
                    break
                elif cmd == 'o':
                    self.command_open_door()
                elif cmd == 'c':
                    self.command_close_door()
                elif cmd == 'f':
                    self.toggle_fault()
                elif cmd == 'b':
                    self.toggle_obstacle()
                elif cmd == 'a':
                    self.toggle_auto_mode()
                elif cmd == 's':
                    self.print_status()
                else:
                    print("[경고] 알 수 없는 명령어입니다.")
                    
            except (EOFError, KeyboardInterrupt):
                print("\n[종료] 시뮬레이터 종료 중...")
                self.running = False
                break
            except Exception as e:
                print(f"[오류] CLI 처리 중 예외: {e}")
    
    def start(self):
        """시뮬레이터 시작"""
        if not self.setup_socket():
            return False
        
        self.running = True
        
        # 수신 스레드 시작
        receiver_thread = threading.Thread(target=self.run_receiver, daemon=True)
        receiver_thread.start()
        
        # CLI 실행 (메인 스레드)
        self.run_cli()
        
        # 정리
        self.cleanup()
        return True
    
    def cleanup(self):
        """리소스 정리"""
        self.running = False
        
        if self.socket:
            try:
                # 멀티캐스트 그룹 떠나기
                group = socket.inet_aton(self.multicast_group)
                mreq = struct.pack('4sL', group, socket.INADDR_ANY)
                self.socket.setsockopt(socket.IPPROTO_IP, socket.IP_DROP_MEMBERSHIP, mreq)
            except:
                pass
            
            self.socket.close()
            print("[정리] 소켓 종료 완료")


def main():
    """메인 함수"""
    simulator = DoorGenderSimulator(
        multicast_group="224.0.0.55",
        port=50001,
        sub_id=0xFF  # 브로드캐스트
    )
    
    simulator.start()


if __name__ == "__main__":
    main()

