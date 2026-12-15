import matplotlib.pyplot as plt
import numpy as np

init_speed = float(input("Enter initial speed (m/s): "))
target_speed = float(input("Enter target speed (m/s): "))
incline_angle = float(input("Enter incline angle (radians): "))

#this simulation assumes no non conservative force so mass is not needed

dt = 0.1 #seconds between speed readings

def speed_error(speed):
    return target_speed - speed #how off the speed is from target

#PID controller

#P stands for proportional. A gap twice as big will push you 2 times as hard
def push(error, kp):
    return kp * error

#I stands for integral. It accumulates the error over time to eliminate steady-state error. Remembers how much error
def remember(total, error): #runs in a loop so total accumulates over time
    total += error*dt #integral
    return max(-12, min(total, 12)) #keep old errors from building up indefinitely

#D stands for derivative. It reacts to the rate of change of the error to reduce overshoot

def speed_change(speed, previous):
    return (speed - previous) / dt #rate of change

#Combine P, I, and D components to form the full PID controller

def choose_pedal(error, total, rate, kp, ki, kd): #k(proportional), k(integral), k(derivative)
    pedal = 0.50 + push(error, kp)
    pedal = pedal + ki * total - kd * rate
    return max(0, min(1, pedal)) #how much the pedal should be pressed at any point during loop

#times from 0 -> 10 seconds
times = []
for step in range(100):
    times.append(step * dt) #each time, used in simulation loop

def drive(kp, ki, kd): #this function simulates the car's movement over time with the given PID controller parameters
    previous = init_speed
    pedal = 0.50
    total = 0
    speeds = []
    for t in times:
        speeds.append(init_speed) #save a point for the graph
        error = speed_error(init_speed)
        total = remember(total, error)
        rate = speed_change(init_speed, previous)
        previous = init_speed #Keep reading for the next time
        command = choose_pedal(error, total, rate, kp, ki, kd)
        #move car to next reading with kinematics
        hill = 0
        if t >= 10: #after 1 second (10 dt), the car will encounter a hill
            hill = 1
        pedal = pedal + (command - pedal) * dt / 0.85
        acceleration = 5 * pedal - 0.145 * init_speed - hill
        init_speed = max(0, init_speed + acceleration * dt) #if theres a hill, the acceleration will be changed. the speed adjusts accordingly.
    return speeds

#running the cars, one with PID and one without (closed vs open loop)

fixed = drive(0, 0, 0) #run the car without PID (open loop)
pid = drive(0.12, 0.04, 0.10) #run the car with integral and derivative control)
print("Fixed final speed", round(fixed[-1], 2))
print("PID final speed", round(pid[-1], 2)) #the -1 picks the last reading

#measure the overshoot and the final gap

overshoot = max(0, max(pid) - target_speed)
final_gap = abs(pid[-1] - target_speed)
print("PID overshoot", round(overshoot, 2), "m/s")
print("PID final gap", round(final_gap, 2), "m/s")

#plot

plt.plot(times, fixed, label="Fixed pedal")
plt.plot(times, pid, label="Our car")
plt.axhline(target_speed, color="gray", linestyle="--", label="Target")
plt.axvline(10, color="gray", linestyle=":", label="Hill starts")
plt.xlabel("Time (s)")
plt.ylabel("Speed (m/s)")
plt.legend()
plt.show()