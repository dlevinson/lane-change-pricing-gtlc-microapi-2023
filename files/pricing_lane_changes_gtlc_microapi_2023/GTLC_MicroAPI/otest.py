from scipy.optimize import least_squares,minimize
def test(x_test):
    return 3*x_test**2+4*x_test-5
x0 = 0.0
bnds = ((0.0,1.0),) 
Q_set_dummy = minimize(test,x0,bounds=bnds)
Q_SO = Q_set_dummy.x
print(Q_SO)