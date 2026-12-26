#!/usr/bin/env python3
"""Robotu W A S D ile sürer; hız komutunu cmd_vel'e yayınlar.

    ros2 run tamr_teleop teleop.py
    ros2 run tamr_teleop teleop.py --ros-args -p linear:=0.3 -p angular:=0.8

Terminal yerine küçük bir pencere kullanır: terminal tuşun bırakıldığını bildirmez ve iki
tuşu (W+A) birlikte okuyamaz.
"""

import signal
import tkinter as tk

from geometry_msgs.msg import Twist
import rclpy
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions

PERIOD_MS = 50
# X11, basılı tutulan tuş için sürekli "bırakıldı, basıldı" çiftleri yollar. Bırakılma
# ancak ardından bu süre içinde yeniden basılma gelmezse gerçektir.
RELEASE_DELAY_MS = 30
# Durunca birkaç kez sıfır yollanır, sonra susulur: cmd_vel'i başka bir düğüm de kullanabilsin
STOP_MESSAGES = 10

SHIFT = "shift"
KEYS = {"w": "w", "a": "a", "s": "s", "d": "d", "shift_l": SHIFT, "shift_r": SHIFT}
IDLE, ACTIVE = "#d9d9d9", "#e67319"


def velocity(pressed, linear, angular, fast):
    """Basılı tuşlardan (doğrusal, açısal) hız. Karşıt tuşlar birbirini götürür."""
    scale = fast if SHIFT in pressed else 1.0
    return (scale * linear * (("w" in pressed) - ("s" in pressed)),
            scale * angular * (("a" in pressed) - ("d" in pressed)))


class Teleop:
    def __init__(self, node):
        self.linear = node.declare_parameter("linear", 0.5).value
        self.angular = node.declare_parameter("angular", 1.0).value
        self.fast = node.declare_parameter("fast", 2.0).value
        self.publisher = node.create_publisher(Twist, "cmd_vel", 1)
        self.pressed = set()
        self.releases = {}    # tuş -> bekleyen bırakılma
        self.stops_left = 0

        self.root = tk.Tk()
        self.root.title("Teleop")
        self.root.resizable(False, False)
        self.labels = {}
        for key, row, column in (("w", 0, 1), ("a", 1, 0), ("s", 1, 1), ("d", 1, 2)):
            label = tk.Label(self.root, text=key.upper(), width=4, height=2,
                             font=("TkDefaultFont", 18, "bold"), relief="raised")
            label.grid(row=row, column=column, padx=4, pady=4)
            self.labels[key] = label
        self.labels[SHIFT] = tk.Label(self.root, text="Shift: hızlı")
        self.labels[SHIFT].grid(row=2, column=0, columnspan=3, sticky="ew", padx=4)
        self.status = tk.Label(self.root, width=30)
        self.status.grid(row=3, column=0, columnspan=3, pady=6)

        self.root.bind("<KeyPress>", self.on_press)
        self.root.bind("<KeyRelease>", self.on_release)
        # Pencere odağı yitirince tuşun bırakıldığı görülmez; robot gitmeyi sürdürmesin
        self.root.bind("<FocusOut>", lambda _event: self.release_all())
        self.root.focus_force()
        self.tick()

    def on_press(self, event):
        key = KEYS.get(event.keysym.lower())
        if key:
            self.cancel_release(key)
            self.pressed.add(key)

    def on_release(self, event):
        key = KEYS.get(event.keysym.lower())
        if key:
            self.cancel_release(key)
            self.releases[key] = self.root.after(RELEASE_DELAY_MS, self.release, key)

    def cancel_release(self, key):
        if key in self.releases:
            self.root.after_cancel(self.releases.pop(key))

    def release(self, key):
        self.releases.pop(key, None)
        self.pressed.discard(key)

    def release_all(self):
        for key in list(self.releases):
            self.cancel_release(key)
        self.pressed.clear()

    def tick(self):
        linear, angular = velocity(self.pressed, self.linear, self.angular, self.fast)
        if linear or angular:
            self.stops_left = STOP_MESSAGES
            self.publish(linear, angular)
        elif self.stops_left:
            self.stops_left -= 1
            self.publish(0.0, 0.0)
        for key, label in self.labels.items():
            label.config(background=ACTIVE if key in self.pressed else IDLE)
        self.status.config(text=f"{linear:+.2f} m/s   {angular:+.2f} rad/s")
        self.root.after(PERIOD_MS, self.tick)

    def publish(self, linear, angular):
        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        self.publisher.publish(twist)


def main():
    # Ctrl+C'yi rclpy değil biz karşılarız: ROS kapanmadan son bir dur komutu gidebilsin
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("teleop")
    teleop = Teleop(node)
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: teleop.root.quit())
    teleop.root.mainloop()    # pencere kapatılınca da döner
    if teleop.stops_left:
        teleop.publish(0.0, 0.0)
        teleop.publisher.wait_for_all_acked(Duration(seconds=0.5))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
