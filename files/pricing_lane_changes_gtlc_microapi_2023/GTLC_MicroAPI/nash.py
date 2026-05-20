import nashpy as nash
import numpy as np

A = np.array([[1, 4], [2, 3]])
B = np.array([[1, 4], [3, 2]])
rps = nash.Game(A,B)
# print(rps.lemke_howson(initial_dropped_label=0))
sol = rps.lemke_howson(initial_dropped_label=0)
p_NE = sol[0][0]
q_NE = sol[1][0]
print(p_NE,q_NE)
