#! /usr/bin/env python3
# Copyright 2023 Open Navigation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from enum import Enum
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point32, Polygon
from lifecycle_msgs.srv import GetState
from opennav_coverage_msgs.action import NavigateCompleteCoverage
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node


class TaskResult(Enum):
    UNKNOWN = 0
    SUCCEEDED = 1
    CANCELED = 2
    FAILED = 3


class CoverageNavigatorTester(Node):

    def __init__(self):
        super().__init__(node_name='coverage_navigator_tester')
        self.goal_handle = None
        self.result_future = None
        self.status = None
        self.feedback = None

        self.coverage_client = ActionClient(self, NavigateCompleteCoverage,
                                            'navigate_complete_coverage')

    def destroy_node(self):
        self.coverage_client.destroy()
        super().destroy_node()

    def toPolygon(self, field):
        poly = Polygon()
        for coord in field:
            pt = Point32()
            pt.x = coord[0]
            pt.y = coord[1]
            poly.points.append(pt)
        return poly

    def navigateCoverage(self, field):
        """Send a `NavToPose` action request."""
        print("Waiting for 'NavigateCompleteCoverage' action server")
        while not self.coverage_client.wait_for_server(timeout_sec=1.0):
            print('"NavigateCompleteCoverage" action server not available, waiting...')

        goal_msg = NavigateCompleteCoverage.Goal()
        goal_msg.frame_id = 'map'
        goal_msg.polygons.append(self.toPolygon(field))

        print('Navigating to with field of size: ' + str(len(field)) + '...')
        send_goal_future = self.coverage_client.send_goal_async(goal_msg,
                                                                self._feedbackCallback)
        rclpy.spin_until_future_complete(self, send_goal_future)
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            print('Navigate Coverage request was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True

    def isTaskComplete(self):
        """Check if the task request of any type is complete yet."""
        if not self.result_future:
            # task was cancelled or completed
            return True
        rclpy.spin_until_future_complete(self, self.result_future, timeout_sec=0.10)
        if self.result_future.result():
            self.status = self.result_future.result().status
            if self.status != GoalStatus.STATUS_SUCCEEDED:
                print(f'Task with failed with status code: {self.status}')
                return True
        else:
            # Timed out, still processing, not complete yet
            return False

        print('Task succeeded!')
        return True

    def _feedbackCallback(self, msg):
        self.feedback = msg.feedback
        return

    def getFeedback(self):
        """Get the pending action feedback message."""
        return self.feedback

    def getResult(self):
        """Get the pending action result message."""
        if self.status == GoalStatus.STATUS_SUCCEEDED:
            return TaskResult.SUCCEEDED
        elif self.status == GoalStatus.STATUS_ABORTED:
            return TaskResult.FAILED
        elif self.status == GoalStatus.STATUS_CANCELED:
            return TaskResult.CANCELED
        else:
            return TaskResult.UNKNOWN

    def startup(self, node_name='bt_navigator'):
        # Waits for the node within the tester namespace to become active
        print(f'Waiting for {node_name} to become active..')
        node_service = f'{node_name}/get_state'
        state_client = self.create_client(GetState, node_service)
        while not state_client.wait_for_service(timeout_sec=1.0):
            print(f'{node_service} service not available, waiting...')

        req = GetState.Request()
        state = 'unknown'
        while state != 'active':
            print(f'Getting {node_name} state...')
            future = state_client.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            if future.result() is not None:
                state = future.result().current_state.label
                print(f'Result of get_state: {state}')
            time.sleep(2)
        return


def main():
    rclpy.init()

    navigator = CoverageNavigatorTester()
    navigator.startup()

    # Some example field
    field = [[-88.45202421884059,42.036299301299984],[-88.45202878052422,42.03625546962536],[-88.45203556254162,42.03611663880292],[-88.45203563164482,42.036115783913296],[-88.45203703165353,42.03610338391718],[-88.4520375729448,42.03610081997753],[-88.45204187296017,42.03608701997777],[-88.45204245933341,42.0360854601616],[-88.4520432313862,42.036083945945684],[-88.45204418286276,42.03608248959209],[-88.45205228286312,42.036071389594134],[-88.45205360202704,42.036069787247676],[-88.45205513811291,42.03606829617836],[-88.45205983811695,42.03606419618101],[-88.4520611256638,42.036063158404104],[-88.45206251844714,42.03606219913341],[-88.45207351844888,42.03605519913051],[-88.45207583570422,42.036053895512374],[-88.45207834601793,42.036052808560555],[-88.45209354600826,42.036047108561924],[-88.45209617603803,42.036046263970654],[-88.45209892166622,42.03604565735577],[-88.45211332165864,42.03604315735715],[-88.4521153599176,42.0360428716455],[-88.45211742353777,42.03604271735073],[-88.45212212352838,42.03604251734597],[-88.4521240123262,42.03604249213631],[-88.45212589798419,42.03604257704243],[-88.45213799798191,42.03604347704635],[-88.45214012197408,42.03604370645932],[-88.45214221025566,42.03604407552696],[-88.45215871025178,42.03604757553079],[-88.45216071501125,42.03604807238686],[-88.4521626538442,42.03604869794998],[-88.45218695384168,42.0360574979497],[-88.45218936884883,42.036058503816854],[-88.45222225737466,42.036074108578],[-88.45224953565159,42.03608592588213],[-88.45225035621763,42.03608629782197],[-88.45251558054908,42.03621196719664],[-88.45260866110597,42.03625348011947],[-88.45276482080644,42.03632101943223],[-88.45276629023044,42.036321708738384],[-88.4527865902327,42.03633200873529],[-88.4527882205343,42.03633291302296],[-88.45278974311233,42.036333916263345],[-88.45280034311367,42.036341516263775],[-88.45280220057458,42.036343007590894],[-88.45280382043897,42.03634464563254],[-88.45281162043577,42.03635354563058],[-88.45281283142835,42.03635508983646],[-88.45281383090939,42.036356715989115],[-88.45281833091255,42.036365115990506],[-88.4528190697767,42.036366707573315],[-88.45281960593276,42.03636834366833],[-88.45282290593133,42.036380943661754],[-88.45282320905227,42.03638242746342],[-88.45282334535688,42.036383924914816],[-88.45282384536424,42.03639822491992],[-88.45282385334154,42.036398770583176],[-88.45282305340078,42.03653917058504],[-88.45282296697255,42.036540617828095],[-88.45282026698175,42.03656431783155],[-88.45282004187436,42.036565677728355],[-88.45281967869255,42.036567020925496],[-88.45281507870891,42.03658122092286],[-88.4528145183743,42.036582678621556],[-88.4528137955094,42.036584096014856],[-88.4528099955217,42.03659069600983],[-88.45280842062326,42.03659297018895],[-88.4528021206254,42.036600670196584],[-88.45280006832822,42.036602809648706],[-88.45279236832577,42.03660970964868],[-88.45279103619286,42.03661080815924],[-88.45278958748138,42.03661182134904],[-88.45278228748408,42.03661652134383],[-88.45277983891238,42.036617905301725],[-88.45277173891287,42.03662190529909],[-88.45276921099271,42.03662299575921],[-88.45276251099288,42.03662549575608],[-88.45276088021738,42.03662604886595],[-88.4527591989114,42.036626510334486],[-88.45274769890817,42.036629310331236],[-88.45274560074597,42.036629744225884],[-88.45274345868295,42.036630035495136],[-88.45271685867387,42.036632735492525],[-88.45271502115025,42.036632868918744],[-88.45242142107026,42.03664576892531],[-88.45242108330565,42.036645781998764],[-88.45232248328874,42.03664908199516],[-88.4523221050184,42.036649092448556],[-88.45224887558733,42.03665068655495],[-88.45216084589457,42.03665407614506],[-88.45215992807982,42.03665409845542],[-88.45212042807226,42.03665449845464],[-88.4521185100062,42.036654461057324],[-88.45210631000585,42.03665386105872],[-88.4521036128393,42.036653614215595],[-88.45209171283902,42.03665201421524],[-88.45208977929038,42.03665169270055],[-88.45208788759996,42.036651254137716],[-88.45207208759346,42.03664705414009],[-88.45207000272231,42.0366464167366],[-88.45206800660377,42.03664563727457],[-88.45206611661636,42.03664472251532],[-88.45205041660888,42.036636322512685],[-88.4520488420083,42.036635404124915],[-88.45204737467411,42.036634391808754],[-88.45204602469047,42.0366332924875],[-88.45203992468723,42.03662789249237],[-88.45203881213419,42.03662682921908],[-88.45203780944406,42.03662570685008],[-88.45203270943951,42.03661950684737],[-88.4520317111577,42.03661816871223],[-88.45203086898093,42.036616772192595],[-88.45202636899116,42.036608372187764],[-88.45202539864364,42.03660615296425],[-88.45202299864427,42.03659915296335],[-88.45202241683243,42.036596829584084],[-88.45201951684642,42.03657872958592],[-88.4520193487501,42.03657684686794],[-88.45201834877835,42.03652374686784],[-88.45201835568663,42.03652299469357],[-88.4520236480014,42.03638080262226],[-88.45202414674183,42.036300610625425],[-88.45202421884059,42.036299301299984]]
    navigator.navigateCoverage(field)

    i = 0
    while not navigator.isTaskComplete():
        # Do something with the feedback
        i = i + 1
        feedback = navigator.getFeedback()
        if feedback and i % 5 == 0:
            print('Estimated time of arrival: ' + '{0:.0f}'.format(
                  Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9)
                  + ' seconds.')
        time.sleep(1)

    # Do something depending on the return code
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('Goal succeeded!')
    elif result == TaskResult.CANCELED:
        print('Goal was canceled!')
    elif result == TaskResult.FAILED:
        print('Goal failed!')
    else:
        print('Goal has an invalid return status!')


if __name__ == '__main__':
    main()
