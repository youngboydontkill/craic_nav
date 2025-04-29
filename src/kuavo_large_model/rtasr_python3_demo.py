# -*- encoding:utf-8 -*-
import shutil
import subprocess
from typing import Iterator
import datetime
import requests
import readline
import json
import time
import binascii
import pyaudio
import wave
import audioop
import time
import os
import sys
import hashlib
import hmac
import base64
from socket import *
import json, time, threading
from websocket import create_connection
import websocket
from urllib.parse import quote
import logging
# reload(sys)
# sys.setdefaultencoding("utf8")
import requests
from tts_ws_python3_demo import tts_xunfei
file_format = "pcm"  # 支持 mp3/flac/pcm

FORMAT = pyaudio.paInt16
CHANNELS = 1
RATE = 16000
CHUNK = 1024
THRESHOLD = 3000  # 音量阈值
SILENCE_DURATION = 1  # 录音结束后静默持续时间（秒）
RECORD_SECONDS = 60  # 最大录音时间
INPUT_FILE = "input.pcm"


def chat():
    # 初始化PyAudio
    audio = pyaudio.PyAudio()
    # 打开流
    stream = audio.open(format=FORMAT,
                        channels=CHANNELS,
                        rate=RATE,
                        input=True,
                        frames_per_buffer=CHUNK)

    print("请开始提问")
    # os.system(f'play -q {START_FILE}')

    frames = []
    recording = False
    silence_start = None
    start_time = time.time()

    while True:
        data = stream.read(CHUNK)
        rms = audioop.rms(data, 2)  # 计算音量

        if rms > THRESHOLD:
            if not recording:
                recording = True
                start_time = time.time()
                print("开始录音")
                silence_start = None
            frames.append(data)
            # 更新静默开始时间
            silence_start = None
        else:
            if recording:
                if silence_start is None:
                    silence_start = time.time()
                elif time.time() - silence_start > SILENCE_DURATION:
                    # 结束录音
                    recording = False
                    break

        if time.time() - start_time > RECORD_SECONDS:
            # 达到最大录音时间，自动停止
            break

    # print("收到")

    # 关闭流
    stream.stop_stream()
    stream.close()
    audio.terminate()

    # 保存录音文件
    with wave.open(INPUT_FILE, 'wb') as wf:
        wf.setnchannels(CHANNELS)
        wf.setsampwidth(audio.get_sample_size(FORMAT))
        wf.setframerate(RATE)
        wf.writeframes(b''.join(frames))

def deepseek_chat(text):
    # api_key = "sk-28cfc16ccddc4134a67590354e51949c"  # 替换为实际DeepSeek API Key
    url = "https://api.deepseek.com/v1/chat/completions"
    
    headers = {
        "Authorization": f"Bearer {api_key}",
        "Content-Type": "application/json"
    }

    payload = {
        "model": "deepseek-chat",  # 使用最新模型
        "messages": [
            {"role": "system", "content": "你叫夸父，是由乐聚机器人研发的功能丰富的人形机器人，回答要简洁专业，控制在60字内"},
            {"role": "user", "content": text}
        ],
        "temperature": 0.2,
        "max_tokens": 1024
    }

    try:
        response = requests.post(url, headers=headers, json=payload)
        response.raise_for_status()  # 自动处理HTTP错误
        reply = response.json()["choices"][0]["message"]["content"]
        
        print("提问：", text)
        print("回答:", reply)
        
        # 调用TTS
        tts_xunfei(reply)
        os.system("play -q output.mp3")
        
    except requests.exceptions.HTTPError as err:
        print(f"HTTP错误: {err}")
    except KeyError:
        print("响应解析失败，检查API返回格式")

class Client():
    def __init__(self):
        base_url = "ws://rtasr.xfyun.cn/v1/ws"
        ts = str(int(time.time()))
        tt = (app_id + ts).encode('utf-8')
        md5 = hashlib.md5()
        md5.update(tt)
        baseString = md5.hexdigest()
        baseString = bytes(baseString, encoding='utf-8')

        apiKey = api_key.encode('utf-8')
        signa = hmac.new(apiKey, baseString, hashlib.sha1).digest()
        signa = base64.b64encode(signa)
        signa = str(signa, 'utf-8')
        self.end_tag = "{\"end\": true}"

        self.sentence = None
        self.ws = create_connection(base_url + "?appid=" + app_id + "&ts=" + ts + "&signa=" + quote(signa))
        self.trecv = threading.Thread(target=self.recv)
        self.trecv.start()

    def send(self, file_path):
        file_object = open(file_path, 'rb')
        try:
            index = 1
            while True:
                chunk = file_object.read(1280)
                if not chunk:
                    break
                self.ws.send(chunk)

                index += 1
                time.sleep(0.04)
        finally:
            file_object.close()

        self.ws.send(bytes(self.end_tag.encode('utf-8')))
        print("send end tag success")

    def recv(self):
        try:
            while self.ws.connected:
                result = str(self.ws.recv())
                if len(result) == 0:
                    print("receive result end")
                    break
                result_dict = json.loads(result)
                # 解析结果
                if result_dict["action"] == "started":
                    print("handshake success, result: " + result)

                if result_dict["action"] == "result":
                    result_1 = result_dict
                    data_str = result_1["data"]
                    # result_2 = json.loads(result_1["cn"])
                    # result_3 = json.loads(result_2["st"])
                    # result_4 = json.loads(result_3["rt"])
                    print("rtasr result: " + result_1["data"])

                if result_dict["action"] == "error":
                    print("rtasr error: " + result)
                    self.ws.close()
                    return
            data_dict = json.loads(data_str)

            words = []
            for rt in data_dict['cn']['st']['rt']:
                for ws in rt['ws']:
                    for cw in ws['cw']:
                        words.append(cw['w'])

            self.sentence = ''.join(words)
            # print(self.sentence)

        except websocket.WebSocketConnectionClosedException:
            print("receive result end")

    def close(self):
        self.ws.close()
        print("connection closed")


if __name__ == '__main__':
    logging.basicConfig()
    # app_id = "79f3f829"
    # api_key = "66b462375ae69cfce522f6a88dcc21b7"
    while True:
        chat()
        file_path = "input.pcm"
        client = Client()
        client.send(file_path)
        client.trecv.join()  # 确保 recv 线程完
        # 在主函数中调用 minimax
        if client.sentence:
            deepseek_chat(client.sentence)

