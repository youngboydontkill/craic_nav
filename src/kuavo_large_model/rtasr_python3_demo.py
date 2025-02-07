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

def minimax(text):
    group_id = "1885232384064897286"
    api_key = "eyJhbGciOiJSUzI1NiIsInR5cCI6IkpXVCJ9.eyJHcm91cE5hbWUiOiJ3dSIsIlVzZXJOYW1lIjoid3UiLCJBY2NvdW50IjoiIiwiU3ViamVjdElEIjoiMTg4NTIzMjM4NDA2OTA5MjI4OSIsIlBob25lIjoiMTU1MzUwNTcyNTYiLCJHcm91cElEIjoiMTg4NTIzMjM4NDA2NDg5NzI4NiIsIlBhZ2VOYW1lIjoiIiwiTWFpbCI6IiIsIkNyZWF0ZVRpbWUiOiIyMDI1LTAyLTA2IDE1OjUxOjAyIiwiVG9rZW5UeXBlIjoxLCJpc3MiOiJtaW5pbWF4In0.BWiR-8KLE0q6VpMoU3u4Hk7RiwgYQEBKqD3AKosVbz9ngNmi62ismv2Ol7LlxOZTT22UHRaIJqy34T1q0DVu473K_pSo6R5-pUPmp3FpdALcmhoXyHxhje7fXiFRYUefhvJwIhOsN3OASPeRDQyMr08lgblsWAETziEi6TtbUPSNKOQae_wqKxXnTJ0raFa_p18h0F_BfWGQ03LSPFFbfU9bhXGiJf8JZBv4E7US2okWD1wLN9lrb_yduaXvnwCcsATlw9X1K4eT0vDOBRiLUNbKrLVDTGbVsR8JuY8kzR56cZU8d3Qds-ZvxpZoXT88zpfo4UO0PwFN9hnZEJGbBg"

    url = f"https://api.minimax.chat/v1/text/chatcompletion_pro?GroupId={group_id}"
    headers = {"Authorization": f"Bearer {api_key}", "Content-Type": "application/json"}

    # tokens_to_generate/bot_setting/reply_constraints可自行修改
    request_body = payload = {
        "model": "abab6.5-chat",
        "tokens_to_generate": 1024,
        "reply_constraints": {"sender_type": "BOT", "sender_name": "Kuavo"},
        "temperature": 0.02,
        'prompt': '回答问题尽量简洁,不要说太多。',
        "messages": [],
        "bot_setting": [
            {
                "bot_name": "Kuavo",
                "content": "我叫夸父，是一个功能丰富的机器人。回答要简洁，不要超六十字",
            }
        ],
        "knowledge_base_param":
            {
                "knowledge_base_id": 909825554542772224     #908551508763131904
            },
    }
    request_body["messages"].append(
        {"sender_type": "USER", "sender_name": "小明", "text": text}
        )
    response = requests.post(url, headers=headers, json=request_body)
    reply = response.json()["reply"]

    date = response.json()
    # print(date)

    # 检查余额不足的情况
    if date.get("base_resp", {}).get("status_code") == 1008:
        print("错误：余额不足，请充值。")
    
        #  将当次的ai回复内容加入messages
    request_body["messages"].extend(response.json()["choices"][0]["messages"])
    
    print("提问：", text, "\n")
    # 输出回答的内容
    print("回答:", reply, '\n')

    tts_xunfei(reply)

    os.system("play -q output.mp3")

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
    app_id = "79f3f829"
    api_key = "66b462375ae69cfce522f6a88dcc21b7"
    while True:
        chat()
        file_path = "input.pcm"
        client = Client()
        client.send(file_path)
        client.trecv.join()  # 确保 recv 线程完
        # 在主函数中调用 minimax
        if client.sentence:
            minimax(client.sentence)

