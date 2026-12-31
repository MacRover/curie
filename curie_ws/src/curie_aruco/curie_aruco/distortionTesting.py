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
        """
        __init__ method for the distortionTestClient class. Creates a client for the key_pose service of curie aruco
        """
        super().__init__('distortion_testing_client')
        self.cli = self.create_client(KeyPose, 'key_pose') # This node specifically calls the key_pose service from curie_aruco NOTE: This service returns values from the cv2 camera frame, NOT the rviz frame
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...') # waiting for the service to be available
        self.req = KeyPose.Request()

    def send_request(self, s):
        """
        the logic underwent when sending requests to the client

        parameters:
        s: the string sent to the client NOTE: call this file using ros2 run and pass this in as an argument (i.e. ros2 run curie_aruco distortion_testing "abcd")

        returns:
        The return value of the service (including the pose)
        """
        self.req.key = s
        self.future = self.cli.call_async(self.req) # calling service and waiting for it to complete
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()


def main(args=None):
    """
    The logic that is run if the file is run as main

    parameters:
    sys.argv[1]: the string that should be passed in when called

    outputs:
    positional data
    testOutput.csv: a csv file outputted to the current working directory. Can be converted to .xlsx to save graphs and check for distortion.
    """
    rclpy.init(args=args)

    distortionClient = distortionTestClient()
    testOutput = open("testOutput.csv", "w")
    for i in str(sys.argv[1]): # iterating through each character in the string passed in
        response = distortionClient.send_request(i) # sending a request for each one
        distortionClient.get_logger().info(
        f'Position of {i} key: {response.pose.pose.position.x}, {response.pose.pose.position.y}, {response.pose.pose.position.z}')
        testOutput.write(f"{i}, {response.pose.pose.position.x}, {response.pose.pose.position.y}, {response.pose.pose.position.z}" + "\n")
    testOutput.close()
    distortionClient.destroy_node() # cleaning up
    rclpy.shutdown()


if __name__ == '__main__':
    main()