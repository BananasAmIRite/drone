import control as ct
import numpy as np
import matplotlib.pyplot as plt

from constants import J, T_max_prop, tau_motors, T_L



s = ct.tf('s')

# ---- TILT CONTROLLERS ----
# MATH (1D): 
#   Assumptions: 
#     - drone already has altitude corrected for, we only worry about tilt
#     - ignore saturation :/
#   Definitions: 
#     - theta = angle (in one dimension)
#     - N_T = normalized thrust
#     - T = N_T * T_max_prop (actual thrust)
#     - controller input: theta_err, controller output: normalized differential thrust [-1, 1]
#
#     J_yy theta'' = 4 * T * T_L * cos(theta)
#     J_yy theta'' = 4 * N_T * T_max_prop * T_L  (small angle assumption) 
# LAPLACE
#     J_yy s^2 THETA(s) = 4 * N_T(s) * T_max_prop * T_L
#   
#     G(s) = THETA(s) / N_T(s) = 4 * T_max_prop * T_L / (J_yy s^2)


G_tilt = 4 * T_max_prop * T_L[2] / (J[1,1] * s**2)

Kp_tilt = 0.0066
Td_tilt = 0.3

C_tilt = Kp_tilt * (1 + Td_tilt * s)
Tau_tilt = 1 / (tau_motors * s + 1)

closed_tilt = ct.feedback(C_tilt * G_tilt * Tau_tilt, 1)

if __name__ == '__main__':
    print(ct.poles(closed_tilt))
    ct.pole_zero_plot(closed_tilt)

    plt.figure()
    ct.root_locus((1 + Td_tilt * s) * G_tilt * Tau_tilt)

    plt.figure()
    ct.step_response(closed_tilt).plot()

    plt.show()