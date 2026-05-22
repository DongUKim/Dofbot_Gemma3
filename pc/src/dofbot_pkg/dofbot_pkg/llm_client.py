from interface_pkg.srv import Prompt
import rclpy
from rclpy.node import Node

import speech_recognition as sr # pip install speechrecognition --break-system-packages
import os

class InputPrompt(Node):

    def __init__(self):
        super().__init__('input_prompt')
        # 마이크 실행중 출력되는 에러코드 무시
        os.environ["PYTHONWARNINGS"] = "ignore"
        os.environ["ALSA_CARD"] = "default"

        self.cli = self.create_client(Prompt, 'get_llm_answer')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('LLM server를 시작해주세요..\n')

        self.req = Prompt.Request()

    def stt(self, order_step):
        recognizer = sr.Recognizer()
        microphone = sr.Microphone()
        self.get_logger().info('음성인식을 시작합니다. 주문을 진행해주세요.\n')

        try:
            with microphone as source:
                self.get_logger().info(f'{order_step}.\n')
                self.get_logger().info('마이크 작동중..')
                audio = recognizer.listen(source, phrase_time_limit=6)

                try:
                    text = recognizer.recognize_google(audio, language='ko')
                    self.get_logger().info(f'인식된 주문 내용: {text}')

                except sr.UnknownValueError:
                    print("인식 실패")
                except sr.RequestError as e:
                    print(f"요청 실패: {e}") 
                except sr.WaitTimeoutError:
                    print("음성 인식 시간 초과")

        except KeyboardInterrupt:
            print("음성 인식을 중지합니다.")

        return text

    def send_prompt(self, prompt_text):
        self.req.prompt = prompt_text
        self.future = self.cli.call_async(self.req)
        self.get_logger().info(f'프롬프트 전송: "{prompt_text}"')

        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()
    
def main(args=None):
    rclpy.init(args=args)
    input_prompt = InputPrompt()

    while True:
        select_mode = input("Prompt 입력 모드를 선택하여주세요.터미널에 직접 입력하시려면 text, 마이크로 입력하시려면 mic를 입력해주세요.\n")

        if select_mode == "text":
            prompt = input("Prompt 입력 대기중...\n")
            response = input_prompt.send_prompt(prompt_text=prompt)
            break
        elif select_mode == "mic":
            stt_prompt_food = input_prompt.stt(order_step="먼저 주문하실 음식을 말씀해주세요.\n")
            stt_prompt_pics = input_prompt.stt(order_step="주문하실 음식을 말씀해주세요.\n")
            stt_prompt_pickup = input_prompt.stt(order_step="픽업방식을 선택해주세요.\n")
            stt_prompt = stt_prompt_food + stt_prompt_pics + stt_prompt_pickup
            response = input_prompt.send_prompt(prompt_text=stt_prompt)
            break
        else:
            print(f'입력하신 모드:"{select_mode}"는 존재하지 않습니다. text 혹은 mic으로 입력하여주세요.')

    input_prompt.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()