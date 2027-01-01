import control as ct
import numpy as np
import matplotlib.pyplot as plt

from constants import J, T_max_prop, tau_motors, m
from tilt_analysis import closed_tilt



s = ct.tf('s')

# ---- POSITION CONTROLLERS ----
# MATH (1D): 
#   Assumptions: 
#     - drone already has altitude corrected for, and we have our tilt controller, we only worry about position
#     - ignore saturation :/
#   Definitions: 
#     - theta = angle (in one dimension)
#     - z = position
#     - N_T = normalized thrust
#     - T = N_T * T_max_prop (actual thrust)
#     - controller input: z_err, controller output: theta ang
#
#     m z'' = 4 * T * sin(theta)
#     m z'' = 4 * T * theta
# LAPLACE
#     m s^2 Z(s) = 4 * T * THETA(s)
#   
#     G(s) = Z(s) / THETA(s) = 4 * T / (m s^2)


G_pos = 9.81 / s ** 2 # 4 * T_max_prop / (m * s**2)

Kp_pos = 0.18
Td_pos = 1

C_pos = Kp_pos * (1 + Td_pos * s)

closed_pos = ct.feedback(C_pos * closed_tilt * G_pos, 1)


if __name__ == '__main__':
    print(ct.poles(closed_pos))
    ct.pole_zero_plot(closed_tilt)
    # ct.pole_zero_plot(closed_pos)

    plt.figure()
    ct.root_locus((1 + Td_pos * s) * closed_tilt * G_pos)

    plt.figure()
    ct.step_response(closed_pos).plot()

    plt.show()