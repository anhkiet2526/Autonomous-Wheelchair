import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist


PUBLISH_PERIOD_MS = 50


def main():
    root = tk.Tk()
    root.title("Test PID và ramp-up xG26")

    rclpy.init()
    node = rclpy.create_node("wheelchair_pid_gui")
    publisher = node.create_publisher(Twist, "/cmd_vel", 1)

    command = Twist()
    status = tk.StringVar(root, value="Dừng")

    def select_direction(label, v, w):
        command.linear.x = v
        command.angular.z = w
        status.set(f"{label} | v={v:.2f} m/s | w={w:.2f} rad/s")
        if rclpy.ok():
            publisher.publish(command)

    def stop(event=None):
        select_direction("Dừng", 0.0, 0.0)

    def publish_periodically():
        if not rclpy.ok():
            root.destroy()
            return

        publisher.publish(command)
        root.after(PUBLISH_PERIOD_MS, publish_periodically)

    def close():
        stop()
        root.destroy()

    directions = (
        ("Tiến", 0.30, 0.00, 0, 1),
        ("Trái", 0.00, 0.30, 1, 0),
        ("Phải", 0.00, -0.30, 1, 2),
        ("Lùi", -0.30, 0.00, 2, 1),
    )

    for label, v, w, row, column in directions:
        tk.Button(
            root,
            text=label,
            width=10,
            height=2,
            command=lambda name=label, vx=v, wz=w: select_direction(name, vx, wz),
        ).grid(row=row, column=column, padx=6, pady=6)

    tk.Button(root, text="Dừng", width=10, height=2, command=stop).grid(
        row=1, column=1, padx=6, pady=6
    )
    tk.Label(root, textvariable=status).grid(
        row=3, column=0, columnspan=3, padx=10, pady=10
    )

    root.bind("<Escape>", stop)
    root.bind("<FocusOut>", stop)
    root.protocol("WM_DELETE_WINDOW", close)

    try:
        publish_periodically()
        root.mainloop()
    finally:
        try:
            if rclpy.ok():
                publisher.publish(Twist())
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
