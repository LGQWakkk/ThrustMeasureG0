import numpy as np
import matplotlib.pyplot as plt

data_file = 'thrust.npy'
data = np.load(data_file)

print(data.shape)

# timestamp | cs1237 | vbat | curr | throttle
timestamp = data[:,0]
cs1237 = data[:,1]
vbat = data[:,2]
curr = data[:,3]
throttle = data[:,4]

# # 绘制cs1237曲线
# plt.plot(timestamp, cs1237)
# plt.xlabel('timestamp')
# plt.ylabel('cs1237')
# plt.show()

# # 绘制电压曲线
# plt.plot(timestamp, vbat)
# plt.xlabel('timestamp')
# plt.ylabel('vbat')
# plt.show()

# # 绘制电流曲线
# plt.plot(timestamp, curr)
# plt.xlabel('timestamp')
# plt.ylabel('curr')
# plt.show()

# # 绘制油门曲线
# plt.plot(timestamp, throttle)
# plt.xlabel('timestamp')
# plt.ylabel('throttle')
# plt.show()
