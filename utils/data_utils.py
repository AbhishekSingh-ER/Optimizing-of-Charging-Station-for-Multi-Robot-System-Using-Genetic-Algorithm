import math


def detect_grid_size(robot_positions, target_pos):
    all_x = []
    all_y = []
    
    for pos in robot_positions:
        x = pos[0]
        y = pos[1]
        all_x.append(x)
        all_y.append(y)
    
    all_x.append(target_pos[0])
    all_y.append(target_pos[1])
    
    max_x = math.ceil(max(all_x))
    max_y = math.ceil(max(all_y))
    actual_max = max(max_x, max_y)
    
    return actual_max + 1


def detect_columns(header):
    cols = []
    for h in header:
        clean_value = h.strip()
        cols.append(clean_value)
    
    capacity_idx = None
    tx_idx = None
    ty_idx = None
    robot_indices = []
    
    for i, c in enumerate(cols):
        low = c.lower()
        if low == 'capacity':
            capacity_idx = i
        if low == 'target_x':
            tx_idx = i
        if low == 'target_y':
            ty_idx = i
    
    x_indices = {}
    for i, c in enumerate(cols):
        low = c.lower()
        if low.endswith('_x') and 'target' not in low:
            prefix = low[:-2]
            if prefix.startswith('r') and prefix[1:].isdigit():
                x_indices[prefix] = i
    
    for i, c in enumerate(cols):
        low = c.lower()
        if low.endswith('_y') and 'target' not in low:
            prefix = low[:-2]
            if prefix in x_indices:
                robot_indices.append((x_indices[prefix], i))
    
    return {
        'capacity_idx': capacity_idx,
        'target_x_idx': tx_idx,
        'target_y_idx': ty_idx,
        'robot_pairs': robot_indices
    }