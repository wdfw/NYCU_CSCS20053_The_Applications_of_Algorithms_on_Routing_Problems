#!/bin/python3
import sys
from math import exp
class Parameters :
    def __init__(self) :
        self.alpha = 0.0 
        self.beta = 0.0 
        self.gamma = 0.0 
        self.delta = 0.0 
        self.via_cost = 5.0 

class Segement :
    def __init__(self, net, x, y, ext, direction):
        self.net = net 
        self.x = x 
        self.y = y ; 
        self.ext = ext 
        self.direction = direction 
    def length(self) :
        if self.direction=="H" :
            return abs(self.ext-self.x)
        else :
            return abs(self.ext-self.y)
    def is_intersect(self, rhs) :
        if self.direction==rhs.direction :
            return False
        else:
            hor_seg = self if self.direction=="H" else rhs 
            ver_seg = self if self.direction=="V" else rhs 

            if hor_seg.x <= ver_seg.x and ver_seg.x <= hor_seg.ext :
                if ver_seg.y <= hor_seg.y and hor_seg.y <= ver_seg.ext :
                    return True
        return False


    def __repr__(self):
        return f'({self.net} {self.x} {self.y} {self.ext} .{self.direction})'
        
class CostStruct :
    def __init__(self, parameters: Parameters) :
        self.parameters = parameters
    
    def caclute_cost(self, initial_num_of_column, segements: list[Segement]) :
        wire_length = 0 
        via_count = 0 
        spill_over_tracks = 0
        channel_width = 0 

        for segement in segements : 
            wire_length += segement.length()

            lx = segement.ext if segement.direction=="H" else segement.x 
            ty = segement.ext if segement.direction=="V" else segement.y 
            spill_over_tracks = max(spill_over_tracks, lx+1-initial_num_of_column) 
            channel_width = max(channel_width, ty-1)

            for segement2 in segements : # 判斷是否交錯, 此寫法A-B交錯時 會計算A->B與A<-B兩次交錯
                if (not segement2 is segement) and segement2.net==segement.net and segement2.is_intersect(segement) :
                    via_count += 1

        p = self.parameters
        cost = p.alpha*exp(channel_width/p.delta) + p.beta*(wire_length+p.via_cost*via_count) + p.gamma*spill_over_tracks

        print(f"Total Wire Length: {wire_length}")
        print(f"# of Vias: {via_count}")
        print(f"# of Spill Over Tracks: {spill_over_tracks}")
        print(f"Channel Width: {channel_width}")
        print(f"Cost: {cost}")

def parse_segements(input) :
    fp = open(input, "r") 
    segements = []
    for line in fp.readlines() :
        if not len(line) or ".end" in line : 
            continue
        elif ".begin" in line :
            net = int(line.split(" ")[-1])
        else :
            direction, x, y, ext = line.split(" ")
            direction = direction[-1]
            x = int(x)
            y = int(y)
            ext = int(ext)
            segements.append(Segement(net, x, y, ext, direction)) 

    return segements

def parse_initial_num_of_column(input) :
    fp = open(input, "r") 
    top_pins = [s for s in fp.readlines()[1].split(" ") if len(s)] 
    return len(top_pins)

if __name__ == "__main__" :
    if len(sys.argv) == 3 :
        source, result = sys.argv[1], sys.argv[2]
        segements = parse_segements(result)

        parameters = Parameters()
        parameters.alpha = 10.0 
        parameters.beta = 0.0001 if "testcase1" in sys.argv[1] else 0.00001
        parameters.delta = 20 if "testcase1" in sys.argv[1] else 40
        parameters.gamma = 5
        parameters.via_cost = 5

        initial_num_of_column = parse_initial_num_of_column(source)
        
        cost = CostStruct(parameters)

        cost.caclute_cost(initial_num_of_column, segements)
    else:
        print(f"Usage: ./{sys.argv[0]} [source file] [result file]")

