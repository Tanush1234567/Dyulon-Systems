# energy model: how many watt hours of a battery a 200 km drone delivery mission needs

import math  # bring math tools
import random  # bring the dice tools
random.seed(42)  # selected randomness for repeatability
gravity = 9.81  # Every kilogram is pulled down with 9.81 newtons of force
air_thickness = 1.225  # one cubic metre of air weighs 1.225 kg at sea level
full_mass_kg = 35  # drone weighs 35 kg
empty_mass_kg = 25  # drone weight 25 kg after dropping load


# make a mini calculator called hover_watts, you give it a push and a list of rotors. lines below tell it what to do
def hover_watts(push_newtons, rotors):
    total_watts = 0  # start with zero watts
    for share, radius_m in rotors:  # look at each rotor, one by one, each rotor has two numbers. call first one share, and second one radius_m
        area = math.pi * radius_m ** 2
        # for each rotor, work out the share of watts it needs to hold up its share of the weight, then add everything up
        total_watts = total_watts + \
            ((share * push_newtons) ** 1.5 / math.sqrt(2 * air_thickness * area))
    return total_watts  # hand back total watts needed to hover


# list the 4 rotors' share of weight and radius in meters
repo_rotors = [(0.35, 0.2794), (0.35, 0.2794), (0.15, 0.2286), (0.15, 0.2286)]
# work out how many watts it takes to hold up 343.35 newtons of weight with 4 identical rotors
print(hover_watts(343.35, [(0.25, 0.1)] * 4))
# shows how many watts drone needs to hold drone up
print(hover_watts(343.35, repo_rotors))

# how many watts drone needs while it climbs after takeoff


# make a calculator called vertical_watts, that needs the rotor list and takeoff time
def vertical_watts(rotors, takeoff_seconds):
    height_m = 100  # drone needs to climb 100 m
    climb_speed = 2  # drone climbs at 2 m/s
    # how fast drone needs to accelerate to reach 100 m in takeoff_seconds
    acceleration = 2 * height_m / takeoff_seconds ** 2
    # the push is the weight + extra push to speed up
    push_newtons = full_mass_kg * (gravity + acceleration)
    # the weight in newtons times how fast we lift it
    return hover_watts(push_newtons, rotors) + full_mass_kg * climb_speed * gravity


# test function: how many watts drone needs to climb 100 m in 20 seconds with 4 identical rotors
print(round(vertical_watts([(0.25, 0.1)] * 4, 20)))

# makes new function, waiting for 2 inputs, will work out energy


def vertical_joules(rotors, takeoff_seconds):
    watts_going_up = vertical_watts(
        rotors, takeoff_seconds)  # get the watts (13,040)
    return watts_going_up * takeoff_seconds  # watts x seconds = energy


print(round(vertical_joules([(0.25, 0.1)] * 4, 20), 2))

# cruise_joules block works out energy needed to fly 100 km flat one way: takes drone's weight, divides by L/D to find drag the motors must cancel, multiplied by the distance


def cruise_joules(lift_over_drag):  # glide ratio goes in
    one_way_m = 100000  # one way 100 km, 100,000 meters
    return full_mass_kg * gravity / lift_over_drag * one_way_m


print(cruise_joules(15))  # test: cruise energy for 100 km with L/D 15

# outbound_joules: energy for trip out = flat 100 km cruise + one climb + one descent


def outbound_joules(rotors, lift_over_drag, takeoff_seconds):
    # flat km + up + down
    return cruise_joules(lift_over_drag) + 2 * vertical_joules(rotors, takeoff_seconds)
# trip back * 25/35


def back_joules(rotors, lift_over_drag, takeoff_seconds):
    return outbound_joules(rotors, lift_over_drag, takeoff_seconds) * empty_mass_kg / full_mass_kg


# test: energy trip back
print(round(back_joules([(0.25, 0.1)] * 4, 15, 20), 2))

# mission_joules: whole mission energy = trip out + trip back


def mission_joules(rotors, lift_over_drag, takeoff_seconds):
    return outbound_joules(rotors, lift_over_drag, takeoff_seconds) + back_joules(rotors, lift_over_drag, takeoff_seconds)


# test: energy for whole mission
print(round(mission_joules([(0.25, 0.1)] * 4, 15, 20)))

# mission_wh: whole mission energy in watt hours = joules / 3600
# make a function called mission_wh, it needs these three things


def mission_wh(rotors, lift_over_drag, takeoff_seconds):
    # hand back the function result with the three things divided by 3600
    return mission_joules(rotors, lift_over_drag, takeoff_seconds) / 3600


# test: whole mission in watt hours
print(round(mission_wh([(0.25, 0.1)] * 4, 15, 20), 2))

# battery_wh: battery size needed mission watt hours x 1.2 (spare) / (0.8 x 0.8)


def battery_wh(rotors, lift_over_drag, takeoff_seconds, efficiency=0.8):
    spare = 1.2  # 20 % extra energy for safety
    usable = 0.8 * efficiency  # only 80% can be drained, and only 80% of that can be used
    return mission_wh(rotors, lift_over_drag, takeoff_seconds) * spare / usable


# test: battery size in watt hours
print(round(battery_wh([(0.25, 0.1)] * 4, 15, 20), 2))

# test: the battery size with a random L/D between 8 and 18 (answer changes per run)
print(round(battery_wh([(0.25, 0.1)] * 4, random.uniform(8, 18), 20), 2))

# test: roll the dice 5 times, each roll picks a new random L/D
for run in range(5):  # repeat the next line 5 times
    print(round(battery_wh([(0.25, 0.1)] * 4, random.uniform(8, 18), 20), 2))

# collect: roll dice 5000 times, keep every answer in a list
battery_sizes = []  # start with an empty box/list
for run in range(5000):  # repeat next line 5000 times
    # roll once, put answer in box
    battery_sizes.append(battery_wh(
        [(0.25, 0.1)] * 4, random.uniform(8, 18), 20))

# test: how many answers are in the box (expect 5000)
print(len(battery_sizes))

# test: smallest and biggest battery out of the 5000 rolls
print(round(min(battery_sizes), 2))  # smallest battery size in the box
print(round(max(battery_sizes), 2))  # biggest battery sizes in the box

# count: how many of the 5000 batteries the small pack can handle
small_pack_wh = 2665  # the small battery from the Sheet
enough_small = 0  # start counter at zero
for size in battery_sizes:  # look at every battery size in the box, one by one
    if size <= small_pack_wh:  # if this size is smaller than or equal to the pack
        enough_small = enough_small + 1  # add one to the counter

# test: how many of the 5000 rolls the small pack can handle
print(enough_small)  # show amount of rows small pack handled

# how many of the 5000 batteries the big pack can handle
big_pack_wh = 4700  # big battery from the Sheet
enough_big = 0  # start counter at zero
for size in battery_sizes:  # look at every battery size in the box, one by one
    if size <= big_pack_wh:  # if this size is smaller or equal to the pack
        enough_big = enough_big + 1  # add one to the counter

# test: how many of the 5000 rolls would work for the big pack
print(enough_big)

# what share of the 5000 rolls can each battery pack handle
# how many rolls had an enough energy for small battery
small_percent = enough_small / len(battery_sizes) * 100
# how many rolls had enough energy for big battery
big_percent = enough_big / len(battery_sizes) * 100

print(round(small_percent, 1))  # show small pack qualifying percent
print(round(big_percent, 1))  # show big pack qualifying percent

# collect: roll all three dice 5000 times, collect results in a box
battery_sizes_both = []  # start with empty box
for run in range(5000):  # repeat lines below 5000 times
    lift_over_drag = random.uniform(8, 18)  # dice 1: glide ratio
    takeoff_seconds = random.uniform(20, 50)  # dice 2: takeoff seconds
    # efficiency random range of 70% - 80%
    efficiency = random.uniform(0.7, 0.8)
    # calculate battery for it
    battery_needed = battery_wh(
        [(0.25, 0.1)] * 4, lift_over_drag, takeoff_seconds, efficiency)
    # add that battery size to the box
    battery_sizes_both.append(battery_needed)

# test: how many answers are in the new box
print(len(battery_sizes_both))

# count: how many of the new rolls the small can handle
enough_small_both = 0  # start counter at zero
for size in battery_sizes_both:  # look at every battery size in box, one by one
    if size <= small_pack_wh:
        enough_small_both = enough_small_both + 1  # add one to the counter

# show: small pack percent of the new box
small_percent_both = enough_small_both / \
    len(battery_sizes_both) * 100  # part divided by whole times 100
print(round(small_percent_both, 1))  # show with one decimal after the dot

# count: how many of the new rolls the big pack can handle
enough_big_both = 0  # start counter at zero
for size in battery_sizes_both:  # look at every battery size in box, one by one
    if size <= big_pack_wh:
        enough_big_both = enough_big_both + 1  # add one to the counter

# show: big pack percent of the new box
big_percent_both = enough_big_both / \
    len(battery_sizes_both) * 100  # part divided by whole times 100
print(round(big_percent_both, 1))  # show with one decimal after the dot

# which inputs matter most
rotors = [(0.25, 0.1)] * 4  # same 4 rotors
base = battery_wh(rotors, 13, 35, 0.75)  # everything at the middle
print("base", round(base))  # middle answer
print("L/D", round(battery_wh(rotors, 18, 35, 0.75)),
      round(battery_wh(rotors, 8, 35, 0.75)))  # best and worst L/D
print("takeoff", round(battery_wh(rotors, 13, 20, 0.75)), round(
    battery_wh(rotors, 13, 50, 0.75)))  # shortest and longest takeoff
print("efficiency", round(battery_wh(rotors, 13, 35, 0.8)), round(
    battery_wh(rotors, 13, 35, 0.7)))  # best and worst efficiency
