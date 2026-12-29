"""is_active를 언제 묻고 어떤 답을 쓸지 (rclpy 없음). 서비스 하나당 하나씩 쓴다.

PERIOD_SEC마다 묻고, 답을 기다리는 동안은 묻지 않는다. 응답이 사라지면(2026-12-29 시뮬에서 1회)
영영 기다리게 되므로 RETRY_SEC 동안 답이 없으면 다시 묻는다.
"""

import math

PERIOD_SEC = 1.0
RETRY_SEC = 2.0


class LifecycleQuery:

    def __init__(self):
        self.active = None              # 마지막 답 (None이면 아직 모름)
        self._sent = 0                  # 마지막으로 보낸 질문 번호
        self._sent_time = -math.inf
        self._answered = 0              # 답을 받은 질문 중 가장 새 번호

    @property
    def waiting(self):
        return self._answered < self._sent

    def due(self, now):
        return now - self._sent_time >= (RETRY_SEC if self.waiting else PERIOD_SEC)

    def sent(self, now):
        """질문을 보냈다고 적고 번호를 돌려준다. 답이 오면 이 번호로 answer()를 부른다."""
        self._sent += 1
        self._sent_time = now
        return self._sent

    def answer(self, number, active):
        """늦게 온 답도 쓰되, 더 새 질문의 답을 이미 받았으면 버린다."""
        if number > self._answered:
            self._answered = number
            self.active = active
