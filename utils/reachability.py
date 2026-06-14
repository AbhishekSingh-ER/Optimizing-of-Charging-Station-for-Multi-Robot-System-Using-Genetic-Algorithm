from collections import deque

def manhattan_distance(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def unreachable_robots(target, robots, stations, capacity, visited_robots=None, visited_stations=None):
    if visited_robots is None:
        visited_robots = set()
    if visited_stations is None:
        visited_stations = set()
    
    queue = deque([target])
    
    while queue:
        curr_target = queue.popleft()
        
        for robot in robots:
            if robot not in visited_robots:
                if manhattan_distance(robot, curr_target) <= capacity:
                    visited_robots.add(robot)
        
        for station in stations:
            if station not in visited_stations:
                if manhattan_distance(station, curr_target) <= capacity:
                    visited_stations.add(station)
                    queue.append(station)
    
    return len(robots) - len(visited_robots)


def all_robots_reachable(robots, target, stations, capacity):
    unreachable_count = unreachable_robots(target, robots, stations, capacity)
    return unreachable_count == 0