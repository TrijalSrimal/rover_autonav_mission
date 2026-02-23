import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
import numpy as np

class TFOffsetNode(Node):
    def __init__(self):
        super().__init__('tf_offset_node')

        # Subscribe to the /tf_unfiltered topic
        self.subscription = self.create_subscription(
            TFMessage,
            '/tf',
            self.tf_callback,
            10
        )

        # Publisher to the /tf topic
        self.tf_publisher = self.create_publisher(TFMessage, '/tf_nav2', 10)

        # Specify the frames you want to apply the offset to
        self.source_frame = 'odom'
        self.target_frame = 'zed_camera_link'

        # Define the offset to apply (in meters)
        self.translation_offset = np.array([0.42, 0.0, 0.6])  # 10 cm in the x direction
        # If needed, you could also define a rotation offset

    def tf_callback(self, msg):
        # Create a new TFMessage to hold the modified transforms
        modified_msg = TFMessage()

        # Loop through each transform in the /tf_unfiltered message
        for transform in msg.transforms:
            # Check if this is the transform we want to modify (between link1 and link2)
            if transform.child_frame_id == self.target_frame and transform.header.frame_id == self.source_frame:
                # Apply the translation offset to the specific transform
                modified_transform = TransformStamped()
                modified_transform.header = transform.header
                modified_transform.child_frame_id = transform.child_frame_id

                # Apply translation offset
                modified_transform.transform.translation.x = transform.transform.translation.x + self.translation_offset[0]
                modified_transform.transform.translation.y = transform.transform.translation.y + self.translation_offset[1]
                modified_transform.transform.translation.z = transform.transform.translation.z + self.translation_offset[2]

                # Copy the original rotation (no change to the rotation)
                modified_transform.transform.rotation = transform.transform.rotation

                # Add the modified transform to the message
                modified_msg.transforms.append(modified_transform)
            else:
                # For all other transforms, keep them unchanged
                modified_msg.transforms.append(transform)

        # Publish the modified TFMessage to the /tf topic
        self.tf_publisher.publish(modified_msg)

def main(args=None):
    rclpy.init(args=args)
    node = TFOffsetNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
