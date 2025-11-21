"""
Robot Arm Line Tracking Car (MicroPython)
로봇팔 라인트레이싱 자율주행차

통합 기능:
- QD007 로봇팔 제어 (5개 서보: Chassis, Shoulder, Elbow, Wrist, Claws)
- QD001 라인트레이싱 (3개 센서)
- WiFi 및 앱 제어
- 장애물 회피 기능
- 따라가기 기능
"""

import network
import socket
import select
import time
import libs.ultrasonic
import libs.vehicle
from machine import Pin, PWM, Timer, ADC
import random
from libs.ACB_CAR_ARM import *
import uasyncio as asyncio
import libs.ACB_CAR_ARM

# 라인트레이싱 센서 핀 정의
left_track_sensor = 35
center_track_sensor = 36
right_track_sensor = 39

# 초음파 센서 핀 정의
Trig_PIN = 13
Echo_PIN = 14

# ADC 초기화 (라인트레이싱 센서)
adc1 = ADC(left_track_sensor)  # 왼쪽 센서
adc1.width(ADC.WIDTH_12BIT)
adc1.atten(ADC.ATTN_11DB)

adc2 = ADC(right_track_sensor)  # 오른쪽 센서
adc2.width(ADC.WIDTH_12BIT)
adc2.atten(ADC.ATTN_11DB)

adc3 = ADC(center_track_sensor)  # 중앙 센서
adc3.width(ADC.WIDTH_12BIT)
adc3.atten(ADC.ATTN_11DB)

# 파라미터 설정
speeds = 190
Black_Line = 2000  # 검은선 임계값
Off_Road = 4000    # 도로 이탈 임계값

val = 0

# PTP 좌표 변수
PTP_X = 0
PTP_Y = 0
PTP_Z = 0

# 명령 상수
CMD_RUN = 1
CMD_GET = 2
CMD_STANDBY = 3
CMD_TRACK_1 = 4  # 2개 센서 라인트레이싱
CMD_TRACK_2 = 5  # 3개 센서 라인트레이싱 (QD001 스타일)
CMD_AVOID = 6
CMD_FOLLOW = 7

data = None

# 초음파 센서 초기화
Ultrasonic = libs.ultrasonic.ACB_Ultrasonic(Trig_PIN, Echo_PIN)

# 자동차 초기화
car = libs.vehicle.ACB_Vehicle()

previousMillis = time.ticks_ms()
timeoutDuration = 3000

# 기능 모드 상수
FUNCTION_MODES = {
    1: "STANDBY",
    2: "FOLLOW",
    3: "TRACK_1",  # 2개 센서 라인트레이싱
    4: "TRACK_2",  # 3개 센서 라인트레이싱
    5: "AVOID"
}

# WiFi 설정
ssid = "Robot_Arm_Car"   # WiFi 이름
password = "12345678"    # WiFi 비밀번호
port = 100               # TCP 서버 포트
http_port = 80           # HTTP 서버 포트

# 전역 변수 초기화
dataLen = 0
index_a = 0
buffer = bytearray(52)
prevc = 0
isStart = False
ED_client = True
WA_en = False
sendBuff = ""
val = 0
st = False

function_mode = "STANDBY"
tcp_server = None
http_server = None
clients = []

# 로봇팔 서보 핀 정의
chassis_pin = 25    # Chassis (회전)
shoulder_pin = 26   # Shoulder (어깨)
elbow_pin = 27      # Elbow (팔꿈치)
wrist_pin = 33      # Wrist (손목)
claws_pin = 4       # Claws (집게)

# 로봇팔 각도 변수
chassis_angle = 90
shoulder_angle = 90
elbow_angle = 90
wrist_angle = 90
claws_angle = 90

record = False


def readBuffer(index):
    """버퍼에서 데이터 읽기"""
    return buffer[index]


def writeBuffer(index, c):
    """버퍼에 데이터 쓰기"""
    buffer[index] = c


def setup():
    """초기 설정"""
    global tcp_server, http_server
    car.move(car.Stop, 0)
    
    # 로봇팔 초기화
    ARM_init(chassis_pin, shoulder_pin, elbow_pin, wrist_pin, claws_pin)
    
    # WiFi AP 모드 설정
    wifi = network.WLAN(network.AP_IF)
    wifi.active(True)
    wifi.config(essid=ssid, password=password, max_clients=5, authmode=network.AUTH_WPA2_PSK)
    print("Ready! Use 'http://{}' to connect".format(wifi.ifconfig()[0]))
    time.sleep(0.1)
    
    # TCP 서버 설정
    tcp_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tcp_server.setblocking(False)  # 논블로킹 모드
    tcp_server.bind(('0.0.0.0', port))
    tcp_server.listen(1)
    
    # HTTP 서버 설정
    http_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    http_server.setblocking(False)  # 논블로킹 모드
    http_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    http_server.bind(('0.0.0.0', http_port))
    http_server.listen(1)


def parse_query_string(query):
    """HTTP 쿼리 문자열 파싱"""
    global val, chassis_angle, shoulder_angle, elbow_angle, claws_angle, wrist_angle, \
        PTP_X, PTP_Y, PTP_Z
    variables = {}
    for param in query.split('&'):
        if '=' in param:
            key, value = param.split('=', 1)
            variables[key] = value
            if key == 'val':
                val = int(value)
            if key == 's1':
                chassis_angle = int(value)
                PTP_X = int(value)  # s1은 chassis 또는 PTP_X로 사용
            if key == 's2':
                shoulder_angle = int(value)
                PTP_Y = int(value)  # s2는 shoulder 또는 PTP_Y로 사용
            if key == 's3':
                elbow_angle = int(value)
                PTP_Z = int(value)  # s3는 elbow 또는 PTP_Z로 사용
            if key == 's4':
                claws_angle = int(value)
            if key == 's5':
                wrist_angle = int(value)
    return variables


def handle_tcp_connection(client):
    """TCP 연결 처리"""
    global isStart, index_a, dataLen, prevc, st, ED_client, previousMillis, data, function_mode
    if (time.ticks_ms() - previousMillis) > timeoutDuration and data is None and st == True:
        function_mode = "STANDBY"
        car.move(car.Stop, 0)
    ready = select.select([client], [], [], 0.00000000001)
    if ready[0]:
        try:
            data = client.recv(1)
            if data:
                previousMillis = time.ticks_ms()
                c = data[0]
                st = False
                if c == 200:
                    st = True
                if c == 0x55 and not isStart:
                    if prevc == 0xff:
                        index_a = 1
                        isStart = True
                else:
                    prevc = c
                    if isStart:
                        if index_a == 2:
                            dataLen = c
                        elif index_a > 2:
                            dataLen -= 1
                        writeBuffer(index_a, c)
                index_a += 1
                if index_a > 120:
                    index_a = 0
                    isStart = False
                if isStart and dataLen == 0 and index_a > 3:
                    isStart = False
                    parse_data()
                    index_a = 0
        except OSError as e:
            function_mode = "STANDBY"
            car.move(car.Stop, 0)
        data = None
    functionMode()


def handle_http_connection(client):
    """HTTP 연결 처리"""
    request = b''
    # 모든 데이터 수신
    while True:
        part = client.recv(1024)
        request += part
        if len(part) < 1024:
            break
    request_str = request.decode('utf-8')

    if request_str.startswith('GET'):
        parts = request_str.split(' ', 2)
        if len(parts) < 2:
            raise ValueError("Invalid request format")
        _, path = parts[:2]

        if '?' in path:
            endpoint, query = path.split('?')
        else:
            endpoint = path
            query = ""

        if endpoint == '/control':
            variables = parse_query_string(query)
            val = variables.get('val')
            val = int(val)
            vals = int(val)
            if vals == 31 or vals == 35:
                response_data = "1"
                response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                client.send(response.encode('utf-8'))

            if vals == 40 or vals == 41:
                if libs.ACB_CAR_ARM.stateCount1 == 0:
                    response_data = "0"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))
                else:
                    response_data = "1"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))

            if vals == 42:
                if libs.ACB_CAR_ARM.stateCount2 == 0:
                    response_data = "0"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))
                else:
                    response_data = "1"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))

            if vals == 43:
                if libs.ACB_CAR_ARM.stateCount3 == 0:
                    response_data = "0"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))
                else:
                    response_data = "1"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))

            if vals == 44:
                if libs.ACB_CAR_ARM.stateCount4 == 0:
                    response_data = "0"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))
                else:
                    response_data = "1"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))

            if vals == 45:
                if libs.ACB_CAR_ARM.stateCount5 == 0:
                    response_data = "0"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))
                else:
                    response_data = "1"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))

            if vals == 46:
                if libs.ACB_CAR_ARM.stateCount6 == 0:
                    response_data = "0"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))
                else:
                    response_data = "1"
                    response = f"HTTP/1.1 200 OK\r\nContent-Length: {len(response_data)}\r\n\r\n{response_data}"
                    client.send(response.encode('utf-8'))


def functionMode():
    """기능 모드 실행"""
    global function_mode
    if function_mode == "FOLLOW":
        model3_func()  # 따라가기 모드
    elif function_mode == "TRACK_1":
        model1_func()  # 2개 센서 라인트레이싱
    elif function_mode == "TRACK_2":
        model4_func()  # 3개 센서 라인트레이싱 (QD001 스타일)
    elif function_mode == "AVOID":
        model2_func()  # 장애물 회피


def parse_data():
    """데이터 파싱"""
    global function_mode
    action = readBuffer(9)
    device = readBuffer(10)
    if action == CMD_RUN:
        function_mode = "STANDBY"
        runModule(device)
    elif action == CMD_STANDBY:
        function_mode = "STANDBY"
        car.move(car.Stop, 255)
    elif action == CMD_TRACK_1:
        function_mode = "TRACK_1"  # 2개 센서 라인트레이싱
    elif action == CMD_TRACK_2:
        function_mode = "TRACK_2"  # 3개 센서 라인트레이싱
    elif action == CMD_AVOID:
        function_mode = "AVOID"  # 장애물 회피
    elif action == CMD_FOLLOW:
        function_mode = "FOLLOW"  # 따라가기
    else:
        pass


# 모드 1: 2개 센서 라인트레이싱 (좌우 센서만 사용)
def model1_func():
    """2개 센서 라인트레이싱 모드"""
    Left_Tra_Value = adc1.read()  # 왼쪽 센서 값 읽기
    Right_Tra_Value = adc2.read()  # 오른쪽 센서 값 읽기

    time.sleep(0.0005)
    
    # 양쪽 센서 모두 검은선 위
    if Left_Tra_Value < Black_Line and Right_Tra_Value < Black_Line:
        car.move(car.Forward, 150)  # 직진
    
    # 왼쪽 센서가 검은선 위, 오른쪽은 흰색 배경
    elif Left_Tra_Value >= Black_Line and Right_Tra_Value < Black_Line:
        car.move(car.Contrarotate, 150)  # 왼쪽으로 회전
    
    # 오른쪽 센서가 검은선 위, 왼쪽은 흰색 배경
    elif Left_Tra_Value < Black_Line and Right_Tra_Value >= Black_Line:
        car.move(car.Clockwise, 150)  # 오른쪽으로 회전
    
    # 양쪽 센서 모두 흰색 배경
    elif Left_Tra_Value >= Black_Line and Right_Tra_Value >= Black_Line:
        car.move(car.Stop, 0)  # 정지


# 모드 4: 3개 센서 라인트레이싱 (QD001 스타일 - 더 정교한 제어)
def model4_func():
    """3개 센서 라인트레이싱 모드 (QD001 스타일)"""
    Left_Tra_Value = adc1.read()  # 왼쪽 센서 값 읽기
    Middle_Tra_Value = adc3.read()  # 중앙 센서 값 읽기
    Right_Tra_Value = adc2.read()  # 오른쪽 센서 값 읽기
    
    time.sleep(0.0005)
    
    # 중앙 센서만 검은선 위 (직진)
    if Left_Tra_Value < Black_Line and Middle_Tra_Value >= Black_Line and Right_Tra_Value < Black_Line:
        car.move(car.Forward, 150)
    
    # 왼쪽과 중앙 센서가 검은선 위 (약간 우회전 필요하지만 직진)
    if Left_Tra_Value < Black_Line and Middle_Tra_Value >= Black_Line and Right_Tra_Value >= Black_Line:
        car.move(car.Forward, 120)
    
    # 중앙과 오른쪽 센서가 검은선 위 (약간 좌회전 필요하지만 직진)
    if Left_Tra_Value >= Black_Line and Middle_Tra_Value >= Black_Line and Right_Tra_Value < Black_Line:
        car.move(car.Forward, 120)
    
    # 왼쪽만 검은선 위 (왼쪽으로 회전)
    elif Left_Tra_Value >= Black_Line and Middle_Tra_Value < Black_Line and Right_Tra_Value < Black_Line:
        car.move(car.Contrarotate, 120)
    
    # 오른쪽만 검은선 위 (오른쪽으로 회전)
    elif Left_Tra_Value < Black_Line and Middle_Tra_Value < Black_Line and Right_Tra_Value >= Black_Line:
        car.move(car.Clockwise, 120)
    
    # 모든 센서가 검은선 위 (넓은 검은선 - 직진)
    elif Left_Tra_Value >= Black_Line and Middle_Tra_Value >= Black_Line and Right_Tra_Value >= Black_Line:
        car.move(car.Forward, 120)


# 모드 3: 따라가기
def model3_func():
    """따라가기 모드"""
    UT_distance = Ultrasonic.get_distance()
    
    if UT_distance < 15:
        car.move(car.Backward, 200)  # 너무 가까움 - 후진
    elif 15 <= UT_distance and UT_distance <= 20:
        car.move(car.Stop, 0)  # 적절한 거리 - 정지
    elif 20 <= UT_distance and UT_distance <= 25:
        car.move(car.Forward, speeds - 70)  # 조금 멀음 - 저속 전진
    elif 25 <= UT_distance and UT_distance <= 50:
        car.move(car.Forward, 220)  # 추종 가능 거리 - 전진
    else:
        car.move(car.Stop, 0)  # 너무 멀어짐 - 정지


# 모드 2: 장애물 회피
def model2_func():
    """장애물 회피 모드"""
    UT_distance = Ultrasonic.get_distance()
    middle_distance = UT_distance
    
    if middle_distance <= 25:
        car.move(car.Stop, 0)  # 장애물 발견 - 정지
        time.sleep(0.1)
        rand_number = random.randint(1, 4)
        if rand_number == 1:
            car.move(car.Backward, 180)
            time.sleep(0.5)
            car.move(car.Move_Left, 180)
            time.sleep(0.5)
        elif rand_number == 2:
            car.move(car.Clockwise, 180)  # 오른쪽으로 회전
            time.sleep(1)
        elif rand_number == 3:
            car.move(car.Contrarotate, 180)  # 왼쪽으로 회전
            time.sleep(1)
        elif rand_number == 4:
            car.move(car.Backward, 180)
            time.sleep(0.5)
            car.move(car.Move_Right, 180)
            time.sleep(0.5)
    else:
        car.move(car.Forward, 180)  # 장애물 없음 - 전진
    time.sleep(0.1)


def runModule(device):
    """자동차 모듈 제어"""
    global speeds
    val = readBuffer(12)
    if device == 0x0C:
        if val == 0x01:
            car.move(car.Forward, speeds)
        elif val == 0x02:
            car.move(car.Backward, speeds)
        elif val == 0x03:
            car.move(car.Move_Left, speeds)
        elif val == 0x04:
            car.move(car.Move_Right, speeds)
        elif val == 0x05:
            car.move(car.Top_Left, speeds)
        elif val == 0x06:
            car.move(car.Bottom_Left, speeds)
        elif val == 0x07:
            car.move(car.Top_Right, speeds)
        elif val == 0x08:
            car.move(car.Bottom_Right, speeds)
        elif val == 0x0A:
            car.move(car.Clockwise, speeds)
        elif val == 0x09:
            car.move(car.Contrarotate, speeds)
        elif val == 0x00:
            car.move(car.Stop, 0)
    elif device == 0x0D:
        speeds = val


# 메인 프로그램 시작
setup()

# 메인 루프
while True:
    global mode
    ready = select.select([tcp_server, http_server], [], [], 0.00000000001)
    if ready[0]:
        if http_server in ready[0]:
            client, _ = http_server.accept()
            handle_http_connection(client)

        if tcp_server in ready[0]:
            client, _ = tcp_server.accept()
            clients.append(client)

    # 로봇팔 직접 입력 제어
    if val == 21:
        chassis_cmd(chassis_angle)
        val = 3
    elif val == 22:
        shoulder_cmd(shoulder_angle)
        shoulder_angle = shoulder_angle
        val = 3
    elif val == 23:
        elbow_cmd(elbow_angle)
        val = 3
    elif val == 24:
        claws_cmd(claws_angle)
        val = 3
    elif val == 29:
        wrist_cmd(wrist_angle)
        val = 3

    # 로봇팔 슬라이더 제어
    elif val == 25:
        silde_chassisCmd(chassis_angle)
        val = 3
    elif val == 26:
        silde_shoulderCmd(shoulder_angle)
        val = 3
    elif val == 27:
        silde_elbowCmd(elbow_angle)
        val = 3
    elif val == 28:
        silde_clawsCmd(claws_angle)
        val = 3
    elif val == 30:
        silde_wristCmd(wrist_angle)
        val = 3

    # 모드 제어
    elif val == 31 and record:
        saveState()  # 상태 저장
        val = 3
    elif val == 32:
        record = True  # 녹화 종료
    elif val == 33:
        record = False  # 녹화 시작
    elif val == 34 and record == False:
        executeStates()  # 상태 실행
        val = 3
    elif val == 35 and record:
        clearSavedStates()  # 저장된 상태 삭제
        val = 3

    # 모드 선택
    elif val == 41:
        libs.ACB_CAR_ARM.mode = 1
        val = 3
    elif val == 42:
        libs.ACB_CAR_ARM.mode = 2
    elif val == 43:
        libs.ACB_CAR_ARM.mode = 3
    elif val == 44:
        libs.ACB_CAR_ARM.mode = 4
    elif val == 45:
        libs.ACB_CAR_ARM.mode = 5
    elif val == 46:
        libs.ACB_CAR_ARM.mode = 6

    # PTP 제어 및 원점 복귀
    elif val == 70:
        Zero()  # 원점 복귀
        val = 3
    elif val == 54:
        PtpCmd(PTP_X, PTP_Y, PTP_Z)  # PTP 제어
        val = 3

    # TCP 클라이언트 연결 처리
    for client in clients:
        handle_tcp_connection(client)

