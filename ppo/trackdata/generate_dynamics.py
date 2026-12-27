import csv, numpy as np
import matplotlib.pyplot as plt
import pandas as pd
import scipy
from scipy.stats import binned_statistic

num_acceleration_points=15

data = pd.read_csv('/Users/fsteele/F1Tenth/swat-f1tenth/ppo/trackdata/dynamics/speed-accel.csv')
speed = np.array(data.iloc[:, 0])
accel = np.array(data.iloc[:, 1])
for idx, x in enumerate(accel):
  if accel[idx] < 0:
    accel[idx]=x*0
  else:
    pass

maxspeed=max(speed)
print(maxspeed)

def pct(v):
  return np.percentile(v,99.7)

def max_adjusted(v):
  return np.max(v)*0.9

def curve_function(x, a, b, c):
    return a * x**2 + b * x + c


bin_means, bin_edges, _ = binned_statistic(
    speed, accel, statistic=pct, bins=30, range=None
)

bin_centers = 0.5 * (bin_edges[:-1] + bin_edges[1:])
popt, pcov = scipy.optimize.curve_fit(curve_function, bin_centers, bin_means)

a, b, c = popt
equation_str = f"y = {a:.3f}x^2 + {b:.3f}x + {c:.3f}"

print(a)
print(b)
print(c)

line, = plt.plot(
    bin_centers,
    curve_function(bin_centers, *popt),
    c="b",
    label=f"fit: {equation_str}",
)


plt.legend()
plt.scatter(speed, accel, c="#D3D3D3")
plt.hlines(bin_means, bin_edges[:-1], bin_edges[1:], colors='r', lw=2,
           label='binned statistic of data')
plt.xlabel("speed, m/s")
plt.ylabel("acceleration, m/s")
#plt.show()

accelpoints=[]
speedpoints = np.arange(0, maxspeed*1.2, maxspeed*1.2/num_acceleration_points)
for i in range(0, (num_acceleration_points-1)):
  speedpoints[i] = x
  accelpoints[i]=speedpoints*(a*x**2+b*x+c)

speedpoints = np.array(speedpoints)
accelpoints = np.array(accelpoints)
accelpoints_2 = np.array(accelpoints)
speedaccel = np.concatenate(speedpoints, accelpoints, accelpoints_2, axis=0)

header_str ="v_mps"/"ax_max_mps2"/"ay_max_mps2"
np.savetxt("/Users/fsteele/F1Tenth/swat-f1tenth/ppo/trackdata/dynamics/"/f"ggv.csv", speedaccel, delimiter="\c", header=header_str)
#UPDATE THIS TU USE RELATIVE PATHING


#DEFINING CONSTANTS
# gearingratio= 11.82
# wheel_mass_kg= 0.104
# rolling_radius_m = 0.042
# drivetrain_efficiency = 0.95
# kv_rating = 3500
# voltage = 7.2
# max_current = 65.0
# rollingresistance = 0.05
# mass_kg = 3
# g=9.81
# motor_mass = 0.260


# max_rpm = voltage*kv_rating
# max_power = voltage*max_current
# enginetorque = (9550*(max_power/1000))/max_rpm
# overalltorque = (enginetorque*gearingratio)

# force = overalltorque/rolling_radius_m
# f_drivetrain_drag = force*(1-drivetrain_efficiency)
# f_rollingresistance = (rollingresistance*mass_kg*g)
# force = force - f_drivetrain_drag 
# force = force - f_rollingresistance

# momentofinertia_wheel = 0.5*(wheel_mass_kg**2)
# masseqwheels = (momentofinertia_wheel*4)/(rolling_radius_m**2)
# masseqmotors = (0.5*(motor_mass**2)*(gearingratio**2)/0.001)/(0.009**2)
# masseq = masseqwheels+masseqwheels
# equivalent_mass = mass_kg + mass_kg*(masseq)

# amax = force/equivalent_mass

# print(amax)

# print(equivalent_mass)

# print(force)