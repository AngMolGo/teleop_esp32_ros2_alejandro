import rclpy
from rclpy.node import Node
import tkinter as tk
from tkinter import Button
from std_msgs.msg import String

class ROS2GUI(Node):
    def __init__(self):
        super().__init__('edu_interface_gui')

        self.publisher = self.create_publisher(String, 'pub_gui', 10)
        self.counter = 0

        self.init_gui()

    def init_gui(self):
        self.root = tk.Tk()
        self.root.title('Boutons de commande')


        self.button1 = Button(self.root, text='Publish Translation', command=self.publish_message)
        self.button1.pack(pady=5)

        self.button2 = Button(self.root, text='Stop Translation', command=self.quit_message)
        self.button2.pack(pady=5)

        self.button3 = Button(self.root, text='Quit', command=self.quit_gui)
        self.button3.pack(pady=5)




    def publish_message(self):
        msg = String()
        msg.data = 'ON'
        self.publisher.publish(msg)

    def quit_message(self):
        msg = String()
        msg.data = 'OFF'
        self.publisher.publish(msg)

    def quit_gui(self):
        self.root.destroy()

    def run(self):
        self.root.mainloop()





def main(args=None):
    rclpy.init(args=args)
    node = ROS2GUI()
    try:
        node.run()
    finally:
        # Cleanup code, if any
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
