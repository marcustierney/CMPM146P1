import math
from math import inf, sqrt
from heapq import heappush, heappop

def box_center(box):
    x1 = box[0]
    x2 = box[1]
    y1 = box[2]
    y2 = box[3]
    return ((x1 + x2) / 2, (y1 + y2) / 2)

def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

def find_containing_box(point, boxes):
    px , py= point
    for b in boxes:
        x1 = b[0]
        x2 = b[1]
        y1 = b[2]
        y2 = b[3]
        if x1 <= px and px <= x2 and y1 <= py and py <= y2:
            return b
    return None

def reconstruct_path(came_from, start, goal):
    path = []
    cur = goal
    while cur != start:
        path.append(cur)
        cur = came_from[cur]
    path.append(start)
    path.reverse()
    return path

def find_path(source_point, destination_point, mesh):
    boxes = mesh['boxes']
    adj = mesh['adj']

    start_box = find_containing_box(source_point, boxes)
    goal_box = find_containing_box(destination_point, boxes)

    if start_box is None or goal_box is None:
        return [], []

    #Forward search
    f_open = []
    heappush(f_open, (0, start_box))
    f_g = {start_box: 0}
    f_parent = {start_box: None}

    #Backward search
    b_open = []
    heappush(b_open, (0, goal_box))
    b_g = {goal_box: 0}
    b_parent = {goal_box: None}

    visited_forward = set()
    visited_backward = set()

    meeting_box = None

    while f_open and b_open:

        #Forward step 
        priority, current_f = heappop(f_open)
        visited_forward.add(current_f)

        if current_f in visited_backward:
            meeting_box = current_f
            break

        for n in adj[current_f]:
            init_cost = f_g[current_f] + distance(box_center(current_f), box_center(n))
            if n not in f_g or init_cost < f_g[n]:
                f_g[n] = init_cost
                f_parent[n] = current_f
                h = distance(box_center(n), box_center(goal_box))
                heappush(f_open, (init_cost + h, n))

        #Backward step
        priority, current_b = heappop(b_open)
        visited_backward.add(current_b)

        if current_b in visited_forward:
            meeting_box = current_b
            break

        for n in adj[current_b]:
            init_cost = b_g[current_b] + distance(box_center(current_b), box_center(n))
            if n not in b_g or init_cost < b_g[n]:
                b_g[n] = init_cost
                b_parent[n] = current_b
                h = distance(box_center(n), box_center(start_box))
                heappush(b_open, (init_cost + h, n))

    if meeting_box is None:
        return [], []

    #Reconstruct box path
    path_forward = reconstruct_path(f_parent, start_box, meeting_box)
    path_backward = reconstruct_path(b_parent, goal_box, meeting_box)
    path_backward.reverse()
    box_path = path_forward + path_backward[1:]

    #Convert box path to point path
    point_path = [source_point]
    for b in box_path:
        point_path.append(box_center(b))
    point_path.append(destination_point)

    visited_boxes = set()
    visited_boxes.update(visited_forward)
    visited_boxes.update(visited_backward)

    return point_path, visited_boxes
