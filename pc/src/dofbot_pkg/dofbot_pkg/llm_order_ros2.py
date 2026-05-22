from langchain_ollama import ChatOllama
import sys
import subprocess
import os
import time
import re
import pandas as pd

class LLM():
    def __init__(self):
        self.gemma = ChatOllama(
            model = "gemma3:4b", # 챗봇의 LLM모델로 Gemma3:4b를 선택
            temperature = 0.0,) # temperature를 가장 낮게 설정하여 일정한 답변이 나오도록 설정
        
        """터미널에서 'ollama serve' 명령어를 백그라운드로 실행합니다 (Ubuntu 24.04 및 이전 버전)."""
        try:
            if os.name == 'nt':
                CREATE_NEW_CONSOLE = 0x00000010
                process = subprocess.Popen(['ollama', 'serve'], creationflags=CREATE_NEW_CONSOLE)
                print("Ollama 서버를 백그라운드로 시작했습니다 (Windows).")
                print(f"프로세스 ID: {process.pid}")
                print("서버를 종료하려면 작업 관리자에서 'ollama serve' 프로세스를 종료하세요.")
            else:  # macOS, Linux (Ubuntu 포함) - detach 옵션 없이 백그라운드 실행
                # 표준 입출력을 /dev/null로 리다이렉션하여 터미널과의 연결을 끊습니다.
                null_fd = os.open(os.devnull, os.O_RDWR)
                process = subprocess.Popen(['ollama', 'serve'],
                                            stdin=null_fd,
                                            stdout=null_fd,
                                            stderr=null_fd,
                                            preexec_fn=os.setsid)
                os.close(null_fd)
                print("Ollama 서버를 백그라운드로 시작했습니다 (Ubuntu 24.04 및 이전 버전).")
                print(f"프로세스 ID: {process.pid}")
                print("서버 상태를 확인하거나 종료하려면 'ps aux | grep ollama' 또는 'kill -9 {process.pid}' 명령어를 사용하세요.")

        except FileNotFoundError:
            print("오류: 'ollama' 명령어를 찾을 수 없습니다. Ollama가 설치되어 있고 PATH 환경 변수에 등록되어 있는지 확인하세요.")
        except Exception as e:
            print(f"예상치 못한 오류가 발생했습니다: {e}")
                

    # Prompt를 터미널에 텍스트에 입력하는 메서드
    def input_prompt(self, prompt = "프롬프트를 입력하시오\n"):
        prompt = input(prompt) # 프롬프트 입력
        return prompt
    
    def chatbot(self):
        answer_list = []

        question = self.input_prompt() # 프롬프트를 question에 저장

        msg = [ # 주문을 처리하기 위한 프롬프트엔지니어링
            {"role": "system", "content": '''너는 주문을 받는 로봇이야. 주문이 들어오면, 너는 딱 포장여부와 주문 메뉴, 메뉴의 수량, 3개의 정보만을 단어로 답변해야해. 홀에는 5개의 테이블밖에 없어.
             만약, 포장여부에 대한 정보를 못받았다면 주문 메뉴, 메뉴의 수량 그리고 non_pickup라고 답변해주고, 메뉴 이름을 못받으면 non_name, 수량을 못받으면 non_pics 라고 답변해줘
             '''},
             {"role": "system", "content":'''
                만약 한개, 두개, 일번,이번 이런식으로 수량이나 번호를 지정하는 한글이 입력되면, 자동으로 아라비안 숫자로 변환해줘. 
              예를 들면 일번이면 1번이고 이번이면 2번으로 변환하면 돼. 세개면 3개고, 네개면 4개야.
'''},
            {"role": "user", "content": "계란초밥 2개 2번 테이블로 갖다주세요"},
            {"role": "assistant", "content": "계란초밥 2개, 2번"},
            {"role": "user", "content": "연어초밥 3개랑 유부초밥 2개 포장이요~"},
            {"role": "assistant", "content": "연어초밥 3개, 유부초밥 2개, 포장"},
            {"role": "user", "content": "우동 4개에 고등어초밥 1개 1번 테이블로 주시면 돼요"},
            {"role": "assistant", "content": "우동 4개, 고등어초밥 1개, 1번"},
            {"role": "user", "content": "우동 4개에 고등어초밥 1개 주시면 돼요"},
            {"role": "assistant", "content": "우동  4개, 고등어초밥 1개, non_pickup"},
            {"role": "user", "content": "우동 2개"},
            {"role": "assistant", "content": "우동 2개, non_pickup"},
            {"role": "user", "content": "2번 테이블로 가져다줘"},
            {"role": "assistant", "content": "non_name non_pics, 2번"},
            {"role": "user", "content": "우동 포장해줘"},
            {"role": "assistant", "content": "우동 non_pics, 포장"},
            {"role": "user", "content": "연어 하나 포장해줘"},
            {"role": "assistant", "content": "연어초밥 1개, 포장"},
            {"role": "user", "content": "고등어 다섯개 포장해줘"},
            {"role": "assistant", "content": "고등어초밥 5개, 포장"},
            {"role": "user", "content": "우동 여섯개 삼번 테이블로 가져다줘"},
            {"role": "assistant", "content": "우동 6개, 3번"},
            {"role": "user", "content": question},
        ]
        if question == 'q': # 프롬프트에 q를 입력하면 종료된다.
            sys.exit()

        for chunk in self.gemma.stream(msg):
            # print(chunk.content, end="", flush=True)
            answer_list.append(chunk.content)
        print("\n")
        print(answer_list)
        return answer_list
    
class ORDER(LLM):
    def __init__(self):
        super().__init__()
        
        stock = {
            '계란초밥' : 2,
            '고등어초밥' : 2,
            '연어초밥' : 2,
            '우동' : 2
        }
        self.df_stock = pd.DataFrame(list(stock.items()), columns=["메뉴", "수량"])
        self.df_order = pd.DataFrame(columns = ['주문 테이블', '계란초밥', '고등어초밥', '연어초밥', '우동']) # 테이블 넘버가 0일 경우 포장

    def print(self):
        print(self.order)

    def parse_order_text(self, text): # LLM 답변을 parsing하여 주문 정보를 데이터로 변환하는 함수
        orders = {}
        table_number = None
        text = "".join(text) # list 내에 쪼개져있는 텍스트들을 하나의 텍스트로 묶음

        # 테이블 번호 또는 포장 여부 추출
        if '포장' in text:
            table_number = 0
        elif 'non_pickup' in text:
            super().chatbot()
        else:
            table_match = re.search(r'(\d+)\s*번', text)
            if table_match:
                table_number = int(table_match.group(1))

        # 메뉴와 수량 매칭 (예: 계란초밥 1개)
        menu_pattern = re.findall(r'([가-힣\s]+)\s*(\d+)\s*개', text)
        for menu, pics in menu_pattern:
            orders[menu.strip()] = int(pics)

        return table_number, orders
    
    def order_process(self):
        order_list = {
            '주문 테이블' : 0, 
            '계란초밥': 0, 
            '고등어초밥': 0,
            '연어초밥': 0, 
            '우동': 0 
        }
        self.order = super().chatbot()
        table_num, order = self.parse_order_text(self.order)
        
        # 주문 테이블을 기록합니다.
        # print("주문한 테이블은", table_num)
        order_list['주문 테이블'] = table_num
        for menu, pics in order.items():
            # '메뉴' 컬럼에서 현재 메뉴와 일치하는 행을 찾고, '수량' 컬럼의 값을 감소시킵니다.
            self.df_stock.loc[self.df_stock['메뉴'] == menu, '수량'] -= pics
            if menu in order_list:
                order_list[menu] = pics
        
        print("현재 재고 상황은", self.df_stock)
        
        negative_stock = self.df_stock[self.df_stock['수량'] < 0]
        if len(negative_stock) > 0 :
            sold_out_menus = ", ".join(negative_stock['메뉴'].tolist())
            print(f"{sold_out_menus} 메뉴는 현재 품절입니다.")
            return 0
        else:
            order_list = pd.DataFrame([order_list])
            self.df_order = pd.concat([self.df_order, order_list], ignore_index=True)
            return self.df_order


if __name__=="__main__":
    order = ORDER()
    # order.print()
    while True:
        menu = order.order_process()
        try:
            if menu == 0:
                break
            else:
                pass
        except:
            pass