import matplotlib.pyplot as plt
import numpy as np
from pyscript import web, when

init_speed_input = web.page["init_speed"]
target_speed_input = web.page["target_speed"]
incline_angle_input = web.page["incline_angle"]
kp_input = web.page["kp"]
ki_input = web.page["ki"]
kd_input = web.page["kd"]


@when("click", "#simulate-button")
def on_click():
    init_speed = float(init_speed_input.value)
    target_speed = float(target_speed_input.value)
    incline_angle = float(incline_angle_input.value)
    kp = float(kp_input.value)
    ki = float(ki_input.value)
    kd = float(kd_input.value)

    #running the cars, one with PID and one without (closed vs open loop)

    fixed = drive(0, 0, 0, init_speed, target_speed, incline_angle) #run the car without PID (open loop)
    pid = drive(kp, ki, kd, init_speed, target_speed, incline_angle, use_feedforward=True) #run the car with integral and derivative control)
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
    plt.axvline(1, color="gray", linestyle=":", label="Hill starts")
    plt.xlabel("Time (s)")
    plt.ylabel("Speed (m/s)")
    plt.legend()
    plt.show()

#only non-conservative force is air resistance which doesn't need mass

dt = 0.1 #seconds between speed readings
max_motor_acceleration = 10.0
max_braking_acceleration = 10.0
drag_coefficient = 0.145
gravity = 9.81

def speed_error(speed, target_speed):
    return target_speed - speed #how off the speed is from target

def pedal_feedforward(angle, target_speed):
    required_acceleration = drag_coefficient * target_speed + gravity * np.sin(angle)
    if required_acceleration >= 0:
        return required_acceleration / max_motor_acceleration
    return required_acceleration / max_braking_acceleration

#PID controller

#P stands for proportional. A gap twice as big will push you 2 times as hard
def push(error, kp):
    return kp * error

#I stands for integral. It accumulates the error over time to eliminate steady-state error. Remembers how much error
def remember(total, error, init_speed): #runs in a loop so total accumulates over time
    total += error*dt #integral
    return max(-1*init_speed, min(total, init_speed)) #keep old errors from building up indefinitely

#D stands for derivative. It reacts to the rate of change of the error to reduce overshoot

def speed_change(speed, previous):
    return (speed - previous) / dt #rate of change

#Combine P, I, and D components to form the full PID controller

def choose_pedal(error, total, rate, kp, ki, kd, base_pedal): #k(proportional), k(integral), k(derivative)
    pedal = base_pedal + push(error, kp)
    pedal = pedal + ki * total - kd * rate
    return max(-1, min(1, pedal)) #negative values apply the brake; positive values apply the throttle

#times from 0 -> 30 seconds
times = []
for step in range(301):
    times.append(step * dt) #each time, used in simulation loop

def drive(kp, ki, kd, init_speed, target_speed, incline_angle, use_feedforward=False): #this function simulates the car's movement over time with the given PID controller parameters
    previous = init_speed
    pedal = 0.50
    total = 0
    speeds = []
    for t in times:
        speeds.append(init_speed) #save a point for the graph
        error = speed_error(init_speed, target_speed)
        total = remember(total, error, init_speed)
        rate = speed_change(init_speed, previous)
        previous = init_speed #Keep reading for the next time
        #move car to next reading with kinematics
        hill = 0
        if t >= 1: #after 1 second (10 dt), the car will encounter a hill
            hill = 1
        angle = incline_angle * hill
        base_pedal = pedal_feedforward(angle, target_speed) if use_feedforward else 0.50
        command = choose_pedal(error, total, rate, kp, ki, kd, base_pedal)
        pedal = pedal + (command - pedal) * dt / 0.85
        hill_acceleration = gravity * np.sin(angle)
        throttle = max(0, pedal)
        brake = max(0, -pedal)
        acceleration = (max_motor_acceleration * throttle
                        - max_braking_acceleration * brake
                        - drag_coefficient * init_speed
                        - hill_acceleration)
        init_speed = max(0, init_speed + acceleration * dt) #if theres a hill, the acceleration will be changed. the speed adjusts accordingly.
    return speeds