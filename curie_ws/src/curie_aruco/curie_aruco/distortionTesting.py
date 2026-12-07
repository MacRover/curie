import sys

from keyboard_interfaces.srv import KeyPose # Our KeyPose command
import rclpy
from rclpy.node import Node

#---------------------------------------------------------------------------------------------------------------------------------------------------------------------
#
# IMPORTANT: Make sure you run this file from the output folder you want it to output to! Also be sure to save as .xlsx rather than .csv or it won't save your graphs!
#
#---------------------------------------------------------------------------------------------------------------------------------------------------------------------

class distortionTestClient(Node):
    """
    distortion testing class intended for the user to enter a code and have the x, y, and z values outputted into a csv file for easier analysis
    """
    def __init__(self):
        super().__init__('distortion_testing_client')
        self.cli = self.create_client(KeyPose, 'key_pose') # This node specifically calls the key_pose service from curie_aruco
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req = KeyPose.Request()

    def send_request(self, s): # The request send logic. Just accepts a string which I will gather from user input
        self.req.key = s
        self.future = self.cli.call_async(self.req)
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()


def main(args=None):
    rclpy.init(args=args)

    distortionClient = distortionTestClient()
    testOutput = open("testOutput.csv", "w")
    for i in str(sys.argv[1]):
        response = distortionClient.send_request(i)
        distortionClient.get_logger().info(
        f'Position of {i} key: {response.pose.pose.position.x}, {response.pose.pose.position.y}, {response.pose.pose.position.z}') # TODO: I'm kinda curious whether this line will provide meaningful output for ALL possible cases. Would like to look into that
        testOutput.write(f"{i}, {response.pose.pose.position.x}, {response.pose.pose.position.y}, {response.pose.pose.position.z}" + "\n") # We should check to see if this line really works. Realistically this should only return the frame relative to the camera but the only way to test is with a camera
    testOutput.close()
    distortionClient.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()