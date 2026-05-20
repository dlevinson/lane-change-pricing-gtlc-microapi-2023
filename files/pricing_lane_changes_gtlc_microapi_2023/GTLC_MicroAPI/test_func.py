from scipy.optimize import least_squares,minimize
import numpy as np
X=1
Y=2
z=3
def sol(k):
    return (Y-k*X-z)**2
k0 = 0.0
bnds = ([0.0],[np.inf]) 
tau_sol = least_squares(sol,k0,bounds=bnds)
# print(tau_sol.x)
beta = np.multiply([-2.383,8.748,-1.809,4.039,9.412],0.132)
print(beta)

