from time import sleep, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Float32MultiArray
from sensor_msgs.msg import JointState
from math import cos, pi
import numpy as np
from control import tf, ss

L= 0.0038
R = 9.23
J = 0.004
b = 0.00474
Kt = 0.546
Ke = 1.6562

# State: (i, w, th)

A = np.array([
    [-R/L,   -Ke/L,   0],
    [ Kt/J,  -b/J,    0],
    [ 0,      1,      0]])

B = np.array([[1/L], [0],[0]])

C = np.eye(3)

D = np.zeros((3, 1))


class Motor_controller(Node):
    def __init__(self):
        super().__init__('motor_controller')
        self.cmd_sub = self.create_subscription(String, '/motor_cmd', self.motor_command, 10)
        self.vel_sub = self.create_subscription(Float32, '/wheel_vel', self.update_wheel_vel, 10)

        self.control_timer = self.create_timer(0.01, self.update_state)
        self.feedback_timer = self.create_timer(0.02, self.feedback2)

        self.current_cmd = 'Sleep'
        self.prev_cmd = 'Sleep'

        self.m = [ss(A,B,C,D), ss(A,B,C,D), ss(A,B,C,D)]

        self.duty = np.array([0.0, 0.0, 0.0])
        self.W_des = np.array([0.0, 0.0, 0.0])
        self.W = 1.0
        self.x = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
        self.error = np.array([0.0, 0.0, 0.0])

        self.acceptable_vel_error = 0.05
        self.reset_vel_error = 5
        self.acc_threshold = 60
        self.min_duty_step = 0.001
        self.d_duty = np.array([1.0, 1.0, 1.0])

        self.state_pub = self.create_publisher(JointState, 'joint_state', 10)
        self.des_w_pub = self.create_publisher(Float32MultiArray, '/desired_W', 10)
        self.duty_pub = self.create_publisher(Float32MultiArray, '/motor_duty', 10)
        self.error_pub = self.create_publisher(Float32MultiArray, '/vel_error', 10)
        self.debug_timer = self.create_timer(0.01, self.debug_helper)
    
    def update_state(self):
        V = self.duty*12

        for i in range(3):
            self.x[i,:] = A @ self.x[i,:].T + B @ V[i]

        msg = JointState()
        msg.name = ["Joint_1", "Joint_2", "Joint_3"]
        
        msg.position = self.x[:,0]
        msg.velocity = self.x[:,1]
        msg.effort = self.x[:,2]
        
        self.pub.publish(msg)

    def update_wheel_vel(self, msg):
        self.W = msg.data

    def motor_command(self, msg):
        self.prev_cmd = self.current_cmd
        self.current_cmd = msg.data
        W = self.W

        if self.prev_cmd != self.current_cmd:
            self.d_duty = np.array([1.0, 1.0, 1.0])
            self.duty = np.array([0.0, 0.0, 0.0])
        
        match self.current_cmd:
            case 'Brake':
                self.W_des = np.array([0.0, 0.0, 0.0])
            case 'Sleep':
                self.W_des = np.array([0.0, 0.0, 0.0])
            case 'Forward':
                self.W_des = np.array([0.0, -W, W])
            case 'Backward':
                self.W_des = np.array([0.0, W, -W])
            case 'Forward-left':
                self.W_des = np.array([-W, 0.0, W])
            case 'Forward-right':
                self.W_des = np.array([W, -W, 0.0])
            case 'Backward-left':
                self.W_des = np.array([-W, W, 0.0])
            case 'Backward-right':
                self.W_des = np.array([W, 0.0, -W])
            case 'Left':
                self.W_des = np.array([-W*cos(pi/3), W, W])
            case 'Right':
                self.W_des = np.array([W*cos(pi/3), -W, -W])
            case 'Rotate_CCW':
                self.W_des = np.array([-W, -W, -W])
            case 'Rotate_CW':
                self.W_des = np.array([W, W, W])
            case 'Motor 1':
                self.W_des = np.array([W, 0.0, 0.0])
            case 'Motor 2':
                self.W_des = np.array([0.0, W, 0.0])
            case 'Motor 3':
                self.W_des = np.array([0.0, 0.0, W])
            case _:
                self.W_des = np.array([0.0, 0.0, 0.0])

    def feedback(self):
        error = self.W_des - self.x[:,1]
        self.error = error

        for i in range(3):
            if self.W_des[i] == 0:
                self.duty[i] = 0
                continue

            if abs(self.x[i,2]) > self.acc_threshold or abs(error[i]) < self.acceptable_vel_error:
                if abs(self.x[i,2]) > self.acc_threshold:
                    self.get_logger().warning("Waiting for acceleation to settle")
                else:
                    self.get_logger().warning("Velocity error deemed acceptable")
                continue

            if abs(error[i]) > self.reset_vel_error:
                self.d_duty[i] = 0.5

            self.d_duty[i] = max(self.d_duty[i] / 2, self.min_duty_step)
            self.duty[i] += np.sign(error[i]) * self.d_duty[i]
        
        self.duty = np.clip(self.duty, -1.0, 1.0)

    def feedback2(self):
        error = self.W_des - self.x[:,1]
        self.error = error

        for i in range(3):
            if self.W_des[i] == 0:
                self.duty[i] = 0
                continue

            if abs(error[i]) < self.acceptable_vel_error:
                self.get_logger().warning("Velocity error deemed acceptable")
                continue

            self.duty[i] += np.sign(error[i]) * 0.003
        
        self.duty = np.clip(self.duty, -1.0, 1.0)

    def debug_helper(self):
        des_w_msg = Float32MultiArray()
        duty_msg = Float32MultiArray()
        error_msg = Float32MultiArray()

        des_w_msg.data = self.W_des
        duty_msg.data = np.concatenate((self.duty, self.d_duty), axis=0)
        error_msg.data = self.error

        self.des_w_pub.publish(des_w_msg)
        self.duty_pub.publish(duty_msg)
        self.error_pub.publish(error_msg)

                 
                

def main(args=None):
    rclpy.init(args=args)
    node = Motor_controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        motor_sleep(node=node)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
