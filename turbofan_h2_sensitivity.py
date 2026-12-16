import numpy as np

from marilib.utils import unit
from marilib.utils import earth
from marilib.utils.read_write import MarilibIO

from marilib.aircraft.aircraft_root import Arrangement, Aircraft
from marilib.aircraft.requirement import Requirement
from marilib.aircraft.design import process

from marilib.aircraft.model_config import ModelConfiguration

import matplotlib.pyplot as plt

import os, sys

class HiddenPrints:
    def __enter__(self):
        self._original_stdout = sys.stdout
        sys.stdout = open(os.devnull, 'w')

    def __exit__(self, exc_type, exc_val, exc_tb):
        sys.stdout.close()
        sys.stdout = self._original_stdout


# Configure airplane arrangement
agmt = Arrangement(body_type = "fuselage",           # "fuselage" or "blended"
                   wing_type = "classic",            # "classic" or "blended"
                   wing_attachment = "low",          # "low" or "high"
                   stab_architecture = "classic",    # "classic", "t_tail" or "h_tail"
                   tank_architecture = "rear",       # "wing_box", "piggy_back" or "pods"
                   number_of_engine = "twin",        # "twin", "quadri" or "hexa"
                   nacelle_attachment = "wing",      # "wing", "rear" or "pods"
                   power_architecture = "tf",        # "tf", "tp", "ef", "ep", "pte", "pte", "extf", "exef"
                   power_source = "fuel",            # "fuel", "battery", "fuel_cell"
                   fuel_type = "liquid_h2")        # "kerosene", "liquid_h2", "Compressed_h2", "battery"

ac = Aircraft("DidierLeNAVION") 

def get_criteria(toOptimize = 'MTOW',range = 2000.,mach = 0.75,capacity = 160,ar = 9.,gi = 0.4,bpr = 12.,tankLength = 10.):

    disa = 0
    cruise_altp = unit.m_ft(35000.)
    cruise_mach = mach
    design_range = unit.m_km(range)
    design_capacity = capacity

    reqs = Requirement(n_pax_ref = design_capacity,
                    design_range = design_range,
                    cruise_mach = cruise_mach,
                    cruise_altp = cruise_altp,
                    model_config = ModelConfiguration)


    
    ac.factory(agmt, reqs)          # Configure the object according to Arrangement, WARNING : arrangement must not be changed after this line

    # overwrite eventually default values for operational requirements
    #-----------------------------------------------------------------------------------------------------------------------
    # Take off
    ac.requirement.take_off.tofl_req = 1800.

    # Approach
    ac.requirement.approach.app_speed_req = unit.convert_from("kt",137.)
    # Climb
    ac.requirement.mcl_ceiling.altp = cruise_altp
    ac.requirement.mcl_ceiling.mach = cruise_mach
    ac.requirement.mcl_ceiling.vz_req = unit.convert_from("ft/min",300.)

    ac.requirement.mcr_ceiling.altp = cruise_altp
    ac.requirement.mcr_ceiling.mach = cruise_mach
    ac.requirement.mcr_ceiling.vz_req = unit.convert_from("ft/min",0.)

    ac.requirement.oei_ceiling.altp = unit.m_ft(14000)

    ac.requirement.time_to_climb.altp1 = unit.convert_from("ft",1500.)
    ac.requirement.time_to_climb.cas1 = unit.convert_from("kt",180.)
    ac.requirement.time_to_climb.altp2 = unit.convert_from("ft",10000.)
    ac.requirement.time_to_climb.cas2 = unit.convert_from("kt",250.)
    ac.requirement.time_to_climb.altp = cruise_altp
    ac.requirement.time_to_climb.ttc_req = unit.convert_from("min",25.)


    # overwrite default values
    ac.airframe.wing.hld_type = 9.     # (max : 10)
    ac.airframe.wing.aspect_ratio = ar     # (max : 12)


    # Specific parameters
    ac.airframe.tank.gravimetric_index = gi
    ac.airframe.tank.volumetric_index = 0.85
    ac.airframe.nacelle.engine_bpr = bpr           # (max : 15)
    ac.airframe.other_nacelle.engine_bpr = bpr      # (max : 15)

    # Design parameters
    ac.airframe.tank.ref_length = tankLength

    # Evaluation process
    proc = "mda"

    eval("process."+proc+"(ac)")  # Run MDA


    # Configure optimization problem
    # ---------------------------------------------------------------------------------------------------------------------
    var = ["aircraft.power_system.reference_thrust",
        "aircraft.airframe.wing.area"]               # Main design variables

    var_bnd = [[unit.N_kN(100.), unit.N_kN(300.)],       # Design space area where to look for an optimum solution
            [100., 300.]]

    # Operational constraints definition
    cst = ["aircraft.performance.take_off.tofl_req - aircraft.performance.take_off.tofl_eff",
        "aircraft.performance.approach.app_speed_req - aircraft.performance.approach.app_speed_eff",
        "aircraft.performance.mcl_ceiling.vz_eff - aircraft.performance.mcl_ceiling.vz_req",
        "aircraft.performance.mcr_ceiling.vz_eff - aircraft.performance.mcr_ceiling.vz_req",
        "aircraft.performance.oei_ceiling.path_eff - aircraft.performance.oei_ceiling.path_req",
        "aircraft.performance.time_to_climb.ttc_req - aircraft.performance.time_to_climb.ttc_eff",
        "aircraft.weight_cg.mfw - aircraft.performance.mission.nominal.fuel_total",
        "aircraft.requirement.max_body_aspect_ratio - aircraft.airframe.body.aspect_ratio"]

    # Magnitude used to scale constraints
    cst_mag = ["aircraft.performance.take_off.tofl_req",
            "aircraft.performance.approach.app_speed_req",
            "unit.mps_ftpmin(100.)",
            "unit.mps_ftpmin(100.)",
            "aircraft.performance.oei_ceiling.path_req",
            "aircraft.performance.time_to_climb.ttc_req",
            "aircraft.weight_cg.mfw",
            "aircraft.requirement.max_body_aspect_ratio"]

    # Optimization criteria
    crt = "aircraft.weight_cg.mtow"

    # Perform an MDF optimization process
    opt = process.Optimizer()
    opt.mdf(ac, var,var_bnd, cst[0:-2],cst_mag[0:-2], crt,method='optim2d_poly',proc=proc)
    # opt.mdf(ac, var,var_bnd, cst,cst_mag, crt)
    algo_points = opt.computed_points
    # algo_points = None


    # Main output
    # ---------------------------------------------------------------------------------------------------------------------
    #ac.draw.view_3d("Vue 3D de l'avion")                           # Draw a 3D view diagram
    #ac.draw.payload_range("Payload-range diagram")                      # Draw a payload range diagram

    io = MarilibIO()
    json = io.to_json_file(ac,'aircraft_output_data')      # Write all output data into a json readable format
    # dico = io.from_string(json)

    io.to_binary_file(ac,'aircraft_binary_object')          # Write the complete Aircraft object into a binary file
    # ac2 = io.from_binary_file('test.pkl')                 # Read the complete Aircraft object from a file


    # Configure design space exploration
    # ---------------------------------------------------------------------------------------------------------------------
    step = [0.1,
            0.1]    # Relative grid step

    data = [["Thrust", "daN", "%8.1f", var[0]+"/10."],
            ["Wing_area", "m2", "%8.1f", var[1]],
            ["Wing_span", "m", "%8.1f", "aircraft.airframe.wing.span"],
            ["MTOW", "kg", "%8.1f", "aircraft.weight_cg.mtow"],
            ["MLW", "kg", "%8.1f", "aircraft.weight_cg.mlw"],
            ["OWE", "kg", "%8.1f", "aircraft.weight_cg.owe"],
            ["MWE", "kg", "%8.1f", "aircraft.weight_cg.mwe"],
            ["Cruise_LoD", "no_dim", "%8.1f", "aircraft.performance.mission.crz_lod"],
            ["Cruise_SFC", "kg/daN/h", "%8.4f", "aircraft.performance.mission.crz_tsfc"],
            ["TOFL", "m", "%8.1f", "aircraft.performance.take_off.tofl_eff"],
            ["App_speed", "kt", "%8.1f", "unit.kt_mps(aircraft.performance.approach.app_speed_eff)"],
            ["OEI_path", "%", "%8.1f", "aircraft.performance.oei_ceiling.path_eff*100"],
            ["Vz_MCL", "ft/min", "%8.1f", "unit.ftpmin_mps(aircraft.performance.mcl_ceiling.vz_eff)"],
            ["Vz_MCR", "ft/min", "%8.1f", "unit.ftpmin_mps(aircraft.performance.mcr_ceiling.vz_eff)"],
            ["TTC", "min", "%8.1f", "unit.min_s(aircraft.performance.time_to_climb.ttc_eff)"],
            ["FUEL", "kg", "%8.1f", "aircraft.weight_cg.mfw"],
            ["Body_AR", "no_dim", "%8.3f", "aircraft.airframe.body.aspect_ratio"],
            ["Cost_Block_fuel", "kg", "%8.1f", "aircraft.performance.mission.cost.fuel_block"],
            ["Std_op_cost", "$/trip", "%8.1f", "aircraft.economics.std_op_cost"],
            ["Cash_op_cost", "$/trip", "%8.1f", "aircraft.economics.cash_op_cost"],
            ["Direct_op_cost", "$/trip", "%8.1f", "aircraft.economics.direct_op_cost"],
            ["CO2_metric", "kg/km/m0.48", "%8.4f", "unit.convert_to('kg/km/m0.48',aircraft.environment.CO2_metric)"]]

    file = "aircraft_explore_design.txt"

    # res = process.eval_this(ac,var)                                  # This function allows to get the values of a list of addresses in the Aircraft
    res = process.explore_design_space(ac, var, step, data, file, proc=proc)      # Build a set of experiments using above config data and store it in a file

    field = toOptimize                                                                  # Optimization criteria, keys are from data
    other = ['MLW']                                                                 # Additional useful data to show
    const = ['TOFL', 'App_speed', 'OEI_path', 'Vz_MCL', 'Vz_MCR', 'TTC', 'FUEL', 'Body_AR']    # Constrained performances, keys are from data
    bound = np.array(["ub", "ub", "lb", "lb", "lb", "ub", "lb", "ub"])                    # ub: upper bound, lb: lower bound
    color = ['red', 'blue', 'violet', 'orange', 'brown', 'yellow', 'black', 'grey']         # Constraint color in the graph
    limit = [ac.requirement.take_off.tofl_req,
            unit.kt_mps(ac.requirement.approach.app_speed_req),
            unit.pc_no_dim(ac.requirement.oei_ceiling.path_req),
            unit.ftpmin_mps(ac.requirement.mcl_ceiling.vz_req),
            unit.ftpmin_mps(ac.requirement.mcr_ceiling.vz_req),
            unit.min_s(ac.requirement.time_to_climb.ttc_req),
            ac.performance.mission.nominal.fuel_total,
            ac.requirement.max_body_aspect_ratio]              # Limit values

    return process.get_optimised_values(file, res, other, field, const, color, limit, bound)[2]

def sensitivity_analysis(nbTest,lowerBound,upperBound,toOptimize = 'MTOW',aircraftRange = False,mach = False,capacity = False,ar = False,gi = False,bpr = False,tankLength = False,plot = True):
    #toOptimize : paramètres à optimiser sous forme de String,on peut mettre 'MTOW','FUEL','Direct_op_cost','CO2_metric'
    #nbTest : nombre de tests
    #lowerBound et upperBound : bornes inférieures et supérieurs
    #plot : True mettra une courbe,False mettra un nuage de points
    xlabel = ""
    v = 0
    if aircraftRange:
        v+= 1
        xlabel = "range"
    if mach:
        v+= 1
        xlabel = "mach"
    if capacity:
        v+= 1
        xlabel = "capacity"
    if ar:
        v+= 1
        xlabel = "aspect ratio"
    if gi:
        v+= 1
        xlabel = "gravimetric index"
    if bpr:
        v+= 1
        xlabel = "bypass ratio"
    if tankLength:
        v+= 1
        xlabel = "tank length"


    datas = [[] for i in range(v)]
    valuesTested = []
    step = (upperBound-lowerBound)/nbTest

    min = int((nbTest+1)*18/60)
    sec = round(((nbTest+1)*18/60 -min)*60)

    print("Démarrage de l'analyse")
    print("Temps estimé : "+str(min)+" min et "+str(sec)+" secondes")

    for i in range(nbTest+1):
        print("Analyse numéro "+ str(i+1))
        t = 0
        with HiddenPrints():    #ce truc me sert à masquer les prints immondes de Thierry
            if aircraftRange:
                datas[t].append(get_criteria(toOptimize=toOptimize,range = lowerBound+i*step))
                t += 1
            if mach:
                datas[t].append(get_criteria(toOptimize=toOptimize,mach = lowerBound+i*step))
                t += 1
            if capacity:
                datas[t].append(get_criteria(toOptimize=toOptimize,capacity = lowerBound+i*step))
                t += 1
            if ar:
                datas[t].append(get_criteria(toOptimize=toOptimize,ar = lowerBound+i*step))
                t += 1
            if gi:
                datas[t].append(get_criteria(toOptimize=toOptimize,gi = lowerBound+i*step))
                t += 1
            if bpr:
                datas[t].append(get_criteria(toOptimize=toOptimize,bpr = lowerBound+i*step))
                t += 1
            if tankLength:
                datas[t].append(get_criteria(toOptimize=toOptimize,tankLength= lowerBound+i*step))
                t += 1    
            for _ in range(t):plt.close()
            valuesTested.append(lowerBound+i*step)   
    
    print("Listes des valeurs testées et du critère obtenu :")
    
    plt.clf()
    plt.title("Critère Optimisé : "+toOptimize)
    plt.xlabel(xlabel)
    plt.ylabel(toOptimize)
    for l in datas:
        print("Résultats : ")
        for i in range(len(l)):
            print(str(valuesTested[i])+" -> "+str(l[i]))
        if plot:
            plt.plot(valuesTested,l)
        else:
            plt.scatter(valuesTested,l)
    #Ajouter une légende si j'ai le temps
    plt.show()
        
def tlar_analysis(bounds,nbTests,toOptimize = "MTOW"):
    #bounds : liste de tuples avec les bornes de capacité,distance,mach
    #nbTests est le nombre de fois ou on va faire varier chaque paramètre donc le nombre d'essais est nbTests^3

    steps = [(b[1]-b[0])/nbTests for b in bounds]

    results = {}

    for capacity in range(nbTests+1):
        for distance in range(nbTests+1):
            for mach in range(nbTests+1):
                c = bounds[0][0]+capacity*steps[0]
                d = bounds[1][1]+distance*steps[1]
                m = bounds[2][2]+mach*steps[2]

                results[(c,d,m)] = get_criteria(toOptimize=toOptimize,range=d,mach=m,capacity=c)

    for k in results.keys():
        print("capacité : "+str(k[0])+" range : "+str(k[1])+" mach : "+str(k[2])+" -> "+str(results[k]))






#sensitivity_analysis(10,0.65,0.75,mach=True,toOptimize="MTOW")

