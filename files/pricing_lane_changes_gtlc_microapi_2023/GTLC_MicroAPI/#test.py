#test
import operator
import numpy as np
sb = [-2,-3,-4,5,6,8,10]
nb = [y for y in sb if y > 0]
d = [nb[i+1]-nb[i] for i in range(len(nb)-1)]
# d.insert(0, 88)
beta = [-0.0062,-0.0117,0.0010,0.0010,0.0,0.0,0.0,0.0]
a=np.exp(2)
ps1=np.array([-0.0062,-0.0117,0.0010,0.0010,0.00,0.00,0.00,0.00]) 
ps2=np.delete(ps1,np.where(ps1==0.0))
sb=[1.0]
s=sb[0]


a= [1,2,3,4]
b=filter(lambda x: x>2, a)

n_bar=np.mean([50,40,30,20,10])
n_L1,n_L2,n_L3,n_L4,n_L5=50,40,30,20,10
n_L=[n_L1,n_L2,n_L3,n_L4,n_L5]
diff=[(y-n_bar)**2 for y in n_L] 


print(diff)