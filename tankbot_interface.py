from bluepy import btle
import time



FRAME_HEADER = 0x55
CMD_SERVO_MOVE = 0x03
CMD_ACTION_GROUP_RUN = 0x06
CMD_ACTION_GROUP_STOP = 0x07
CMD_ACTION_GROUP_SPEED = 0x0B
CMD_GET_BATTERY_VOLTAGE = 0x0F 
BATTERY_VOLTAGE = 0x0F  
ACTION_GROUP_RUNNING = 0x06
ACTION_GROUP_STOPPED  = 0x07
ACTION_GROUP_COMPLETE = 0x08

BLE_MAC = "48:87:2D:62:A1:DC"
BLE_SERVICE_UUID = "FFE0"
BLE_CHARACTERISTIC_UUID = "FFE1"


def to_int8(A): return A%(1<<8)
def GET_LOW_BYTE(A): return to_int8(A)
def GET_HIGH_BYTE(A): return to_int8(A>>8)
def BYTE_TO_HW(A, B): return ((to_int8(A)<<8) | to_int8(B))


class Servo:
	id = 0
	position = 0  
	

class BLEDelegate(btle.DefaultDelegate): 
	buf = bytearray(16)
	is_get_frame_header = False
	frame_header_count = 0
	data_length = 2
	data_count = 0
	
	def __init__(self, tank_bot):
		DefaultDelegate.__init__(self)
		self.tank_bot = tank_bot

	def handleDiscovery(self, dev, isNewDev, isNewData): 
		pass
		
	def handleNotification(self, cHandle, data):
		for rx in data:
			if not self.is_get_frame_header:
				if rx == 0x55:
					self.frame_header_count += 1
					if self.frame_header_count == 2:
						self.frame_header_count = 0
						self.is_get_frame_header = True
						self.data_count = 1
				else:
					self.is_get_frame_header = False
					self.data_count = 0
					self.frame_header_count = 0
			if self.is_get_frame_header:
				self.buf[self.data_count] = rx
				if self.data_count == 2:
					self.data_length = self.buf[self.data_count]
					if self.data_length < 2 or self.data_length > 8:
						self.data_length = 2
						self.is_get_frame_header = False
				self.data_count += 1
				if self.data_count == self.data_length+2:
					self.is_get_frame_header = False
					
					cmd = self.buf[3]
					if cmd==BATTERY_VOLTAGE:
						self.tank_bot.battery_voltage = BYTE_TO_HW(self.buf[5], self.buf[4])
						self.tank_bot.is_get_battery_volt = True
					elif cmd==ACTION_GROUP_RUNNING:
						self.tank_bot._is_running = True
					elif cmd in [ACTION_GROUP_COMPLETE, ACTION_GROUP_STOPPED]:
						self.tank_bot._is_running = False



class TankBot:
	ble = None
	is_get_battery_volt = False
	battery_voltage = 0
	_is_running = False
	num_of_acting_group_running = 0xFF
	action_group_run_times = 0

	def __init__(self):
		init_ble()
		
	def init_ble(self):
		while True:
			try:
				self.ble_dev = btle.Peripheral(BLE_MAC)
				self.ble_service_uuid = btle.UUID(BLE_SERVICE_UUID)
				self.ble_dev.setDelegate(BLEDelegate(self))
				service = self.ble_dev.getServiceByUUID(self.ble_service_uuid)
				characteristics = self.ble_dev.getCharacteristics()
		
				for char in characteristics:
					if(char.uuid == BLE_CHARACTERISTIC_UUID): 
						self.ble = char
						return
			except:
				pass
	
	def move_servo(self, servo_id: int, position: int, time: int):
		if servo_id > 31 or time <= 0:
			return
		buf = [
			FRAME_HEADER,
			FRAME_HEADER,
			8,
			CMD_SERVO_MOVE,             
			1,                      
			GET_LOW_BYTE(time),
			GET_HIGH_BYTE(time),     
			servo_id,
			GET_LOW_BYTE(position),
			GET_HIGH_BYTE(position),
		]
		self.ble.write(bytes(buf))
			
	def move_servos(self, servos: list, num: int, time: int):
		if num < 1 or num > 32 or time <= 0:
			return
		buf = [
			FRAME_HEADER,
			FRAME_HEADER,
			num * 3 + 5,
			CMD_SERVO_MOVE, 
			num,
			GET_LOW_BYTE(time),
			GET_HIGH_BYTE(time),
		]
		for i in range(num):
			buf.extend([
				servos[i].id,
				GET_LOW_BYTE(servos[i].position),
				GET_HIGH_BYTE(servos[i].position),
				])
		self.ble.write(bytes(buf))

	def move_servos2(self, num: int, time: int, *args):
		if num < 1 or num > 32 or time <= 0 or len(args)==0:
			return
		buf = [
			FRAME_HEADER,
			FRAME_HEADER,
			num * 3 + 5,
			CMD_SERVO_MOVE, 
			num,
			GET_LOW_BYTE(time),
			GET_HIGH_BYTE(time),
		]
		for i in range(num):
			buf.extend([
				args[2*i],
				GET_LOW_BYTE(args[2*i+1].position),
				GET_HIGH_BYTE(args[2*i+1].position),
				])
		self.ble.write(bytes(buf))

	def run_action_group(self, num_of_action: int, times: int):
		buf = [
			FRAME_HEADER,
			FRAME_HEADER,
			5,
			CMD_ACTION_GROUP_RUN,
			num_of_action,
			GET_LOW_BYTE(times),
			GET_HIGH_BYTE(times)
		] 
		self.ble.write(bytes(buf))
		
	def stop_action_group(self):
		buf = [
			FRAME_HEADER,
			FRAME_HEADER,
			2,
			CMD_ACTION_GROUP_STOP
		]
		self.ble.write(bytes(buf))
	
	def set_action_group_speed(self, num_of_action: int, speed: int):
		buf = [
			FRAME_HEADER,
			FRAME_HEADER,
			5,
			CMD_ACTION_GROUP_SPEED,
			num_of_action,
			GET_LOW_BYTE(speed),
			GET_HIGH_BYTE(speed)
		]
		self.ble.write(buf)
	
	def set_all_action_group_speed(self, speed: int):
		self.set_action_group_speed(0xFF, speed)
		
	def get_battery_volt(self) -> int:
		if self.is_get_battery_volt:
			self.is_get_battery_volt = False
			return self.battery_voltage
		return -1
	
	def get_battery_volt2(self, timeout: int) -> int:
		self.is_get_battery_volt = False
		self.send_cmd_get_battery_volt()
		timeout += time.time()
		
		while not self.is_get_battery_volt:
			if timeout < time.time():
				return -1
		return battery_voltage
		
	def wait_for_stopping(self, timeout: int) -> bool:
		while _is_running:
			if timeout < time.time():
				return False
		return True
	
	def send_cmd_get_battery_volt(self):
		buf = [
			FRAME_HEADER,
			FRAME_HEADER,
			2,
			CMD_GET_BATTERY_VOLTAGE
		]
		self.is_get_battery_volt = False
		self.ble.write(bytes(buf))
		
	def is_running(self):
		return _is_running
	
		
			
