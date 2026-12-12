import matplotlib.pyplot as plt

target = 20
dt = 0.1 #seconds between speed readings

def speed_error(speed):
    return target - speed #how off the speed is from target

print(speed_error(17), speed_error(22))

#PID controller

#P stands for proportional. A gap twice as big will push you 2 times as hard
def push(error, kp):
    return kp * error

print(push(speed_error(17), 0.12))

#I stands for integral. It accumulates the error over time to eliminate steady-state error. Remembers how much error
def remember(total, error): #runs in a loop so total accumulates over time
    total += error*dt #integral
    return max(-12, min(total, 12)) #keep old errors from building up indefinitely

print(remember(0, speed_error(18)))

#D stands for derivative. It reacts to the rate of change of the error to reduce overshoot

def speed_change(speed, previous):
    return (speed - previous) / dt #rate of change

print(round(speed_change(18.1, 18.0), 2), 1)

#Combine P, I, and D components to form the full PID controller

def choose_pedal(error, total, rate, kp, ki, kd): #k(proportional), k(integral), k(derivative)
    pedal = 0.58 + push(error, kp)
    pedal = pedal + ki * total - kd * rate
    return max(0, min(1, pedal))

print(round(choose_pedal(1, 2, 1, 0.12, 0.04, 0.10), 2)) #example use

#times from 0 -> 320
times = []
for step in range(321):
    times.append(step * dt)

def drive(kp, ki, kd): #this function simulates the car's movement over time with the given PID controller parameters
    speed = 12 #init speed
    previous = speed
    pedal = 0.58
    total = 0
    speeds = []
    for t in times:
        speeds.append(speed) #save a point for the graph
        error = speed_error(speed)
        total = remember(total, error)
        rate = speed_change(speed, previous)
        previous = speed #Keep reading for the next time
        command = choose_pedal(error, total, rate, kp, ki, kd)
        #move car to next reading with kinematics
        hill = 0
        if t >= 14:
            hill = 1
        pedal = pedal + (command - pedal) * dt / 0.85
        acceleration = 5 * pedal - 0.145 * speed - hill
        speed = max(0, speed + acceleration * dt) #if theres a hill, the acceleration will be changed. the speed adjusts accordingly.
    return speeds

#running the cars, one with PID and one without (closed vs open loop)

fixed = drive(0, 0, 0) #run the car without PID (open loop)
pid = drive(0.12, 0.04, 0.10) #run the car with integral and derivative control)
print("Fixed final speed", round(fixed[-1], 2))
print("PID final speed", round(pid[-1], 2)) #the -1 picks the last reading

#measure the overshoot and the final gap

overshoot = max(0, max(pid) - target)
final_gap = abs(pid[-1] - target)
print("PID overshoot", round(overshoot, 2), "m/s")
print("PID final gap", round(final_gap, 2), "m/s")

#plot

plt.plot(times, fixed, label="Fixed pedal")
plt.plot(times, pid, label="Our car")
plt.axhline(target, color="gray", linestyle="--", label="Target")
plt.axvline(14, color="gray", linestyle=":", label="Hill starts")
plt.xlabel("Time (s)")
plt.ylabel("Speed (m/s)")
plt.legend()
plt.show()