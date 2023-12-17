import serial
from datetime import datetime
import time


ser =serial.Serial('/dev/ttyUSB0',115200,timeout=5) 
ser.open 
#ts = int('1284101485')
#print(datetime.utcfromtimestamp(ts).strftime('%Y-%m-%d %H:%M:%S'))

#qmsg=bytearray([ord('b'),2,ord('b'),ord('?')])

#qmsg=bytearray()
# SET TIME..
tmsg=bytearray([ord('b'),5,ord('T')])  # Works
tba=int(time.time()).to_bytes(4,byteorder='little')
tmsg.extend(tba)
# END SET TIME

#tmsg=bytearray([ord('b'),2,ord('b'),ord('?')])   # Works :Quesry State
#tmsg=bytearray([ord('b'),3,ord('b'),ord('s'),7+64])   # Set valves Works
#tmsg=bytearray([ord('b'),2,ord('b'),ord('l')])   # LOG Get WORKS
#tmsg=bytearray([ord('b'),12,ord('b'?),ord('d'),0xAA,5,0,60,0,5,0x0b,0x17,0x2c,0x1a])   # Set Defs WORKS
#tmsg=bytearray([ord('t'),2,ord('b'),ord('w')])   # Write ROM WORKS

def convtstamp(astr):
#    print(" ".join([hex(x) for x in astr]))
#    print(int(astr[3]*(2^24)))
    if len(astr)==4:
        utime=astr[0]+astr[1]*256+astr[2]*65536+astr[3]*pow(2,24)
#        print("   ** GOT Stamp:"+str(utime))
        stimeout=str(datetime.fromtimestamp(utime)) 
    else:
        print(len(astr))
        stimeout='ERR Bad Time'
    return stimeout
    
    
quitflag=0

#print('Sending:'+str(tmsg))
if (ser.is_open):

    while  quitflag is 0:
        myc=input(">")
        if myc == '?':
            print("Status Request. ( Use 'h' for help")
            ser.write(b'tt?\r')
            aline=ser.read_until(b'\r')
            if len(aline)==0:
                print('....EMPTY!')
                quitflag=1
            print(aline)
            aline=ser.readline()
            print(aline)
        elif myc == '?b':
            print("Status Binary Request")
            tmsg=bytearray([ord('b'),2,ord('b'),ord('?')])   
            ser.write(tmsg)
            aline=ser.readline()
            if len(aline)==0:
                print('....EMPTY!')
                quitflag=1
#            aline=ser.readline() # The main data..
#            print(" ".join([hex(x) for x in aline]))
            if len(aline)>20:
                print(convtstamp(aline[7:11]),end=' ')
                print("Defaults:")
                print("  Days of week:"+str("{0:b}".format(aline[11]))) # the Days for turn on.
                mymin=aline[12]+aline[13]*256
                myhr=int(mymin/60)
                mymin=mymin%60
                print("  Time:  "+str(myhr)+":"+str(mymin))
                mymin=aline[14]+aline[15]*256
                mys=mymin%60
                mymin=int(mymin/60)
                print("  Length:"+str(mymin)+" min "+str(mys)+" sec")
                print("  Valves:"+str("{0:b}".format(aline[16])))
                myBt=aline[17]+aline[18]*256
                myBt=myBt/1000
                mySol=aline[19]+aline[20]*256
                mySol=mySol/1000
                my12v=aline[21]+aline[22]*256
                my12v=my12v/1000
                st=aline[23]
                print("  Batt :"+str(myBt)+"V",end='')
                if st&0x80 : print(" Good")
                else: print(" Bad!")
                print("  Solar:"+str(mySol)+"V",end='')
                if st&0x20 : print(" Charging")
                else: print(" Not Charging")
                print("  12V  :"+str(my12v)+"V",end='')
                if st&0x40 : print(" On")
                else: print(" Off")
            else: print("Bad Response")
        elif myc == 'l':
            print("LOG Request")
            tmsg=bytearray([ord('b'),2,ord('b'),ord('l')])   
            ser.write(tmsg)
            aline=ser.readline()
            if len(aline)==0:
                print('....EMPTY!')
                quitflag=1
            print(str(aline))
            
#            print(" ".join([hex(x) for x in aline]))
            if aline[0:3]==b'BOK': aline=aline[1:]
            print("  Time          Batt      Solar      12V        State     LogType ")
            while len(aline)>13:  
                print(" ".join([hex(x) for x in aline]))
                print(str(aline))
                print(" ")
                print(convtstamp(aline[4:8]),end=' ')
                myBt=aline[8]+aline[9]*256
                myBt=myBt/1000
                mySol=aline[10]+aline[11]*256
                mySol=mySol/1000
                my12v=aline[12]+aline[13]*256
                my12v=my12v/1000
                st=aline[14]
                print(str(myBt)+"V",end='')
                if st&0x80 : print(" Good",end=' ')
                else: print(" Bad! ",end='')
                print(str(mySol)+"V",end='')
                if st&0x20 : print(" Charging",end=' ')
                else: print(" Not Charging",end=' ')
                print(str(my12v)+"V",end='')
                if st&0x40 : print(" On",end=' ')
                else: print(" Off",end=' ')

                print("State:"+str("{0:b}".format(aline[14])),end=' ')
                print("Type:"+str("{0:b}".format(aline[15])))
                
                aline=ser.readline()
            
        elif myc == 'q':
            print("Quitting")
            quitflag = 1
        elif myc == 'h':
            print ("?...Remote Status (text)")
            print ("?b..Remote Status (binary)")
            print ("sn.. Turn on channel n ")
            print ("on.. Turn off channel n ")
            print ("S.. Turn ON ALL channel ")
            print ("O.. Turn off ALL channel ")
            print ("T...Set the time")
            print ("L...Print the log")
            print ("?..Remote Status")
        elif myc[0] == 's':
            ch=myc[1]
            if ((int(ch) >0) and (int(ch) <5)):
                tmsg=b'tts'+bytes(ch,'utf-8')+b'\r' #bytearray([ord('b'),3,ord('b'),ord('s'),7+64])
                ser.write(tmsg)
                aline=ser.readline()
                print(aline)
                aline=ser.readline()
                print(aline)
        elif myc[0] == 'c':
            ch=myc[1]
            if ((int(ch) >0) and (int(ch) <5)):
                tmsg=b'ttc'+bytes(ch,'utf-8')+b'\r' #bytearray([ord('b'),3,ord('b'),ord('s'),7+64])
                ser.write(tmsg)
                aline=ser.readline()
                print(aline)
                aline=ser.readline()
                print(aline)
        elif myc[0] == 'S':
            tmsg=bytearray([ord('b'),3,ord('b'),ord('s'),7+64])   # Set valves Works
            ser.write(tmsg)
            aline=ser.readline()
            print(aline)
#                aline=ser.readline()
#                print(aline)
        elif myc[0] == 'O':
            tmsg=bytearray([ord('b'),3,ord('b'),ord('s'),0+64])   # Set valves Works
            ser.write(tmsg)
            aline=ser.readline()
            print("Turn Off. Reply:"+str(aline))
        elif myc == 'R':
            ser.write(b'R')
            aline=ser.readline()
            print("Read anything. Reply:"+str(aline))
#                aline=ser.readline()
#                print(aline)
        elif myc[0] == 'T':
            tmsg=bytearray([ord('b'),5,ord('T')])  # Works
            # ADd the unix time stamp. 37800 = 10.5 hours ( Summer time).
            tba=(int(time.time())+37800).to_bytes(4,byteorder='little')
            tmsg.extend(tba)
            ser.write(tmsg)
            aline=ser.readline()
            print("Time Set. Reply:"+str(aline))
        else:
            print ("Not recognised")


#    while not radio.receiveDone():
    time.sleep(1)



ser.close()             # close port



# mymode_t def_mode  = {
#    0xff, // WHat days? ff= all days -  
#    2, // Which Hour? (minutes since 12am) 6am
##    60, // How long turn on? Seconds.. 300 = 5 minutes
#    0x05 // Which Valves? ALL ON!! 

# Returned from "b?" request..
#        memcpy(buf+1,now(),4); // time
#        memcpy(buf+5,(char*) &def_mode,6);
#        memcpy(buf+11,(char*) &myst,7);
