"""시험용 lifecycle_manager is_active 서비스 2개.

active_after_sec(sim time) 뒤부터 success=true. -1이면 끝까지 false (S4).
drop_responses가 N이면 서비스마다 처음 N번은 요청을 받고도 응답을 보내지 않는다 (S32).
"""

from rclpy.node import Node
from std_srvs.srv import Trigger

from mm_task_manager.run import run

SERVICES = ('/lifecycle_manager_localization/is_active',
            '/lifecycle_manager_navigation/is_active')


class MockLifecycle(Node):

    def __init__(self):
        super().__init__('mock_lifecycle')
        self.active_after = self.declare_parameter('active_after_sec', 0.0).value
        drop = self.declare_parameter('drop_responses', 0).value
        for name in SERVICES:
            self._drop_first(self.create_service(Trigger, name, self._handle), name, drop)

    def _drop_first(self, service, name, count):
        """처음 count번의 응답은 보내지 않고 버린다."""
        send = service.send_response
        left = [count]

        def send_or_drop(response, header):
            if left[0] > 0:
                left[0] -= 1
                self.get_logger().info(f'dropped response of {name}')
                return
            send(response, header)

        service.send_response = send_or_drop

    def _handle(self, request, response):
        now = self.get_clock().now().nanoseconds * 1e-9
        response.success = self.active_after >= 0.0 and now >= self.active_after
        return response


def main(args=None):
    run(MockLifecycle, args)
