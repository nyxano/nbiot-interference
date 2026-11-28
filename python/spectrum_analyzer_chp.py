import argparse
import pyvisa
import time
import csv

device = None  # ustawiane w main()

def konfiguracja():
	device.write('*RST')  
	time.sleep(1)
	print(device.query('*IDN?')) 
	time.sleep(1)
	device.write('CONF:CHP') 
	time.sleep(1)
	device.write('FREQ:STAR 800MHz')
	time.sleep(1)
	device.write('FREQ:STOP 873MHz')
	time.sleep(1)
	#device.write('CALC:MARK1:STAT ON') #- STAN na ON
	#time.sleep(2)
	#device.write('CALC:MARK1:WIDT:TYPE ZONE') # Trzeba jednak odpalic tryb na zone
	#time.sleep(2)
	#device.write('CALC:MARK1:WIDT:DIV 10') #- nie dziala strona okolo 141 powalczyc, jak nie stestowac CHP ON po definicji markera czyli po tej funkcji
	#time.sleep(2)
	device.write('CALC:MARK:AOFF') #- Jak nic dzialac nie bedzie to stestowac to aby wylaczyc marker 
	time.sleep(2)
	#print(device.query('CALC:MARK:WIDT?'))
	#time.sleep(10)
	device.write('DISP:WIND:TRAC:Y:RLEV -20DBM') # strona 56 
	time.sleep(3)
	device.write('BAND 100KHZ')  
	time.sleep(3)
	device.write('BAND:VID 30KHZ') 
	time.sleep(1)
	device.write('CHP:BAND:INT 25MHZ') # - to okej problem jest z markerem width
	time.sleep(3)
	
	print(device.query('CHP:BAND:INT?'))
	time.sleep(2)
	#device.write('CHP ON') # strona 56 
	#time.sleep(3)
	#device.write('CHP:FREQ:INT 1MHZ') 
	#time.sleep(3)
	#device.write('CALC:CHP:FREQ:INT 24.5MHZ') # to stestowac 
	#time.sleep(3)
	#device.write('CHP:FREQ:SPAN 24MHz') # to stestowac 
	#time.sleep(3)
	#print(device.query('CALC:CHP:FREQ:INT?'))
	#device.write('INIT:CONT ON') 
	#time.sleep(5)
	
		
	# do ustawienia bandwidthu [:SENSe]:CHPower:BANDwidth:INTegration <freq>

	#device.write('FREQ:CENT 836.5MHz')  
	#time.sleep(1)

# Pętla która realizuje pomiary
def pomiary(liczba_probek):
	tablica_probek=[]
	for i in range(liczba_probek):
		czas_pomiarow =time.ctime()
		moc_sygnalu_odbieranego = device.query('READ:CHP:CHP?') #MEAS:CHP:CHP? lub FETC-;;-
		tablica_probek.append([moc_sygnalu_odbieranego])
		print(f"Pomiar {i + 1}: Czas ={czas_pomiarow}, Moc kanału ={moc_sygnalu_odbieranego}") #wartosci w terminalu
	return tablica_probek
# Zapis CSV
def plik_kon_csv(tablica_probek):
	with open("Logs_uplink.csv",'w',newline='') as file:
		writer =csv.writer(file)
		for i in tablica_probek:
			writer.writerow(i)

def main():
	global device
	parser = argparse.ArgumentParser(description='Pomiar mocy kanalu (CHP) przez SCPI')
	parser.add_argument('address', help='adres IP analizatora widma')
	args = parser.parse_args()
	rm = pyvisa.ResourceManager()
	device = rm.open_resource(f'TCPIP::{args.address}::INSTR')
	konfiguracja()
	tablica_probek = pomiary(1000)
	plik_kon_csv(tablica_probek)
	device.close()
	rm.close()

if __name__ == "__main__":
 main()
