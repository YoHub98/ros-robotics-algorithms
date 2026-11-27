#! /usr/bin/env python3

import rospy
from std_msgs.msg import String

import numpy as np
from matplotlib import pyplot as plt
from std_msgs.msg import Float32MultiArray


class BayesFilter:
    def __init__(self):
        self.belief = np.zeros((20, 20))  # initial belief
        self.belief[10][10] = 1  # We know our initial position with 100% certainity

        self.action_probs = None
        self.obs_probs = None

        self.showPlot = bool(rospy.get_param("show_plot", True))
        self.plotRate = rospy.Rate(float(rospy.get_param("plot_rate", 1)))

        self.updateSub = rospy.Subscriber(
            name="robot", data_class=String, callback=self.estimationCb, queue_size=1
        )
        self.beliefPub = rospy.Publisher(
            name="belief", data_class=Float32MultiArray, queue_size=1
        )

        if self.showPlot:
            plt.ion()
            plt.rcParams["grid.color"] = (0.5, 0.5, 0.5, 0.1)
            self.fig = plt.figure()
            self.update_plot()

    def run(self):
        sleep_rate = rospy.Rate(1)
        while not rospy.is_shutdown():
            self.update_plot()
            sleep_rate.sleep()

    def estimationCb(self, msg):
        cmd_list = str.split(msg.data, " ")

        if self.action_probs is None or self.obs_probs is None:
            print("Please setup models first.")
            return

        for cmd in cmd_list:
            if (
                cmd[0].capitalize() == "R"
                or cmd[0].capitalize() == "L"
                or cmd[0].capitalize() == "U"
                or cmd[0].capitalize() == "D"
            ):
                print(f"Got Action: {cmd.capitalize()}")
                steps = int(cmd[1:])
                for _ in range(steps):
                    self.belief = self.action_update(cmd[0].capitalize())
                    #self.update_plot() # Commenting because getting bad callback 
                    self.plotRate.sleep()
            elif cmd[0].capitalize() == "X" or cmd[0].capitalize() == "Y":
                print(f"Got Observation: {cmd.capitalize()}")
                self.belief = self.observation_update(cmd.capitalize())
                self.update_plot()
                self.plotRate.sleep()
            else:
                print("Invalid input received.")
                continue

    def update_plot(self):
        if self.showPlot:
            try:
                for ax in self.fig.axes:
                    if ax.get_label() == "<colorbar>":
                        self.fig.delaxes(ax)
                self.fig.clear()
            except:
                pass
    
            plt.title("Robot Belief Model")
            plt.imshow(self.belief, origin="lower")
            plt.xticks(np.arange(0, 20, 5))
            plt.yticks(np.arange(0, 20, 5))
            plt.xticks(np.arange(0.5, 20.5, 1))
            plt.yticks(np.arange(0.5, 20.5, 1))
            plt.grid(True, which="minor")
            try:
                plt.colorbar()
            except:
                pass
            self.fig.canvas.draw()
            self.fig.canvas.flush_events()
        msg = Float32MultiArray()
        msg.data = self.belief.flatten()
        self.beliefPub.publish(msg)

    """
        DO NOT CHANGE ANYTING ABOVE THIS LINE

        TO-DO: Implement the following functions to complete the Bayes Filter        
    """

    def setupModels(self):
    	# Initialize the arrays for action and observation probabilities
        self.action_probs = [0.2, 0.6, 0.2] #None
        self.obs_probs = [0.1, 0.2, 0.4, 0.2, 0.1] #None


    def action_update(self, motion):
        """Prediction step for one unit action ('U', 'D', 'L' or 'R').

        The robot moves 0, 1 or 2 cells with probabilities self.action_probs. When a move
        would leave the grid, its probability lands on the last valid cell in that
        direction (the assignment's edge rule), so no probability mass is lost.
        """
        dx, dy = {"U": (0, 1), "D": (0, -1), "L": (-1, 0), "R": (1, 0)}[motion]
        rows, cols = self.belief.shape
        new_belief = np.zeros_like(self.belief)
        for y in range(rows):
            for x in range(cols):
                p = self.belief[y, x]
                if p == 0:
                    continue
                for steps, p_step in enumerate(self.action_probs):
                    nx = min(max(x + dx * steps, 0), cols - 1)
                    ny = min(max(y + dy * steps, 0), rows - 1)
                    new_belief[ny, nx] += p * p_step
        return new_belief / new_belief.sum()

    def observation_update(self, obs):
        """Correction step for an observation 'Xn' or 'Yn'.

        The sensor reports the true column/row with p=0.4, one off with 0.2 each and two off
        with 0.1 each. Off-grid probability is folded onto the nearest valid index.
        """
        axis, index = obs[0], int(obs[1:])
        rows, cols = self.belief.shape
        n = cols if axis == "X" else rows
        likelihood = np.zeros(n)
        for offset, p in zip(range(-2, 3), self.obs_probs):
            likelihood[min(max(index + offset, 0), n - 1)] += p
        new_belief = self.belief * (likelihood[np.newaxis, :] if axis == "X" else likelihood[:, np.newaxis])
        total = new_belief.sum()
        if total == 0:
            rospy.logwarn("observation %s is impossible under the current belief; ignoring it", obs)
            return self.belief
        return new_belief / total


"""
    DO NOT CHANGE ANYTING BELOW THIS LINE
"""
if __name__ == "__main__":
    rospy.init_node("Bayes_Estimator")
    bayes_estimator = BayesFilter()
    bayes_estimator.setupModels()
    bayes_estimator.run()

