from DBDynamics import Bee
import time

m = Bee('COM9', baudrate=250000)
m.scanDevices()
m.stop()
