
import numpy as np

IN2M = 1/39.37
LB2KG = 1/2.205

LBIN2_TO_KGM2 = 2.9264e-4

# COORDINATE SYSTEM

# X UP
# Y FORWARD
# Z LEFT



# physical constants
J = np.diag([1.086, 0.583, 0.571]) * LBIN2_TO_KGM2 # onshape z, y, x or z, x, y
T_max_prop = 3.53 # 360g * 9.81 kg/m^2
T_L = np.array([0.164 - (-0.899), 0.637 - (-3.697), 2.621 - 0.444]) * IN2M # onshape z y x

m = 0.221 * LB2KG # kg


# assumed constants
tau_motors = 0.04 # time to spin to 63%