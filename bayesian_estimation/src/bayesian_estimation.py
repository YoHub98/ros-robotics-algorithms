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
        '''
        Args:
        motion: string of direction of action. Can only be 'U', 'D', 'L', 'R'
        
        Function estimationCb() in this file calls this function when it receives an action command n times. Uses the current belief (self.belief) and the action to compute the new belief.
        
        Returns:
        new_belief: numpy array of new belief after action update
        '''
        new_belief = np.zeros(self.belief.shape)
        
        # Compute new belief and return based on current "motion" and current belief from self.belief
        # Task 1: ===============================================

        # Perform the action update here
        
        rows = self.belief.shape[0]
        cols = self.belief.shape[1]

        dx = 0
        dy = 0
        
        if motion == 'U':
            dy = 1
        elif motion == 'D':
            dy = -1
        elif motion == 'L':
            dx = -1
        elif motion == 'R':
            dx = 1

        
        for y in range(rows):
            for x in range(cols):
                current_cell = self.belief[y][x]
                
                for step_index in range(len(self.action_probs)):
                    step_probability = self.action_probs[step_index]
          
                    new_x = x + dx * step_index
                    new_y = y + dy * step_index
                    
                    if new_x >= 0 and new_x < cols and new_y >= 0 and new_y < rows:
                        new_belief[new_y][new_x] += current_cell * step_probability
                    
        new_belief = np.around(new_belief, decimals=3)
        new_belief = new_belief / np.sum(new_belief)
        
        # ========================================================
        
        return new_belief

    def observation_update(self, obs):
        '''
        Args:
        obs: string of observation. Is of the form 'Xn' or 'Yn' where n is index of the observation. X10 means that the sensor thinks that all X values with index 10 are likely to be true. Y5 would mean that all Y values with index 5 are likely to be true.
        
        Function estimationCb() in this file calls this function when it receives an observation command. Uses the current belief (self.belief) and the observation to compute the new belief.
        
        Returns:
        new_belief: numpy array of new belief after sensor update
        '''
        new_belief = np.zeros(self.belief.shape)

        # Compute belief and return based on current "obs" and current belief from self.belief
        # Task 2: ===============================================

        # Perform the sensor update here
        
        direction = obs[0]
        index = int(obs[1:])

        rows = self.belief.shape[0]
        cols = self.belief.shape[1]

        for y in range(rows):
            for x in range(cols):
                if direction == 'X':
                    compare_index = x
                else:
                    compare_index = y
                for offset in range(-2, 3):
                    obs_prob = self.obs_probs[offset + 2]
                    if compare_index == index + offset:
                        new_belief[y][x] = self.belief[y][x] * obs_prob

        new_belief = np.around(new_belief, decimals=3)
        new_belief = new_belief / np.sum(new_belief)
        
        # ========================================================
        return new_belief


"""
    DO NOT CHANGE ANYTING BELOW THIS LINE
"""
if __name__ == "__main__":
    rospy.init_node("Bayes_Estimator")
    bayes_estimator = BayesFilter()
    bayes_estimator.setupModels()
    bayes_estimator.run()

