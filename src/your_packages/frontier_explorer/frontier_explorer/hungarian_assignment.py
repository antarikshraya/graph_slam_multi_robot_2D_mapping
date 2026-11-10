import numpy as np

def reduce_rows(matrix: list):
    """subtract minimum value from each row from that row

    Args:
        matrix (list): cost matrix
    """

    for row in matrix:
        row_min = min(row)
        for i in range(len(row)):
            row[i] -= row_min


def reduce_cols(matrix:list):
    """subtract the minimum value from each column from that column

    Args:
        matrix (list): cost matrix
    """

    for j in range(len(matrix[0])):
        col_min = matrix[0][j]
        for i in range(len(matrix)):
            if matrix[i][j] <= col_min:
                col_min = matrix[i][j]

        for i in range(len(matrix)):
            matrix[i][j] -= col_min


def find_independent_zeros(matrix:list):
    """_summary_

    Args:
        matrix (list): cost matrix

    Returns:
        List: indices of independent zeros found in the matrix
    """

    n = len(matrix)
    column_assignment = [-1] * n

    def find_match(row, visited_columns):

        for col in range(n):

            if matrix[row][col] == 0 and not visited_columns[col]:

                visited_columns[col] = True

                if column_assignment[col] == -1:
                    column_assignment[col] = row
                    return True

                else:
                    previous_row = column_assignment[col]

                    if find_match(previous_row, visited_columns):
                        column_assignment[col] = row
                        return True

        return False

    for row in range(n):
        visited_columns = [False] * n
        find_match(row, visited_columns)

    independent_zeros = []

    for col, row in enumerate(column_assignment):
        if row != -1:
            independent_zeros.append((row, col))

    return independent_zeros


def find_minimum_lines(matrix, independent_zeros):
    """get th enumber of horizontal and vertical lines needed to cover every zeros

    Args:
        matrix (_type_): _description_
        independent_zeros (_type_): _description_
    """


def assign_frontiers_hungarian(utilities:dict):
    """_summary_

    Args:
        utilities (dict): keyvalue pair of robot_id(int): (frontier(x, y), utility)
    """

    # since we most likely have more frontiers than the number of robots,
    # we would need to add dummy values since hungarian assg needs nxn matrix

    # create cost matrix
    cost_matrix = []
    for robot_id in utilities:
        row = []
        for frontier, utility in utilities[robot_id]:
            row.append(-utility)

        cost_matrix.append(row)

    # cost_matrix = np.array(cost_matrix)

    # add dummy values wherever needed to make it nxn (padding basically)

    rows = len(cost_matrix)
    cols = len(cost_matrix[0])

    print("Cost Matrix before padding")
    print(cost_matrix)

    if rows < cols:  # more frontiers than robots
        for i in range(cols - rows):
            cost_matrix.append([0.0]*cols)
    if cols < rows:  # more robots than frontiers
        for row in cost_matrix:
            row.extend([0.0] * (rows - cols))

    print("Cost matrix after padding")
    print(cost_matrix)

    # subtract row minima
    reduce_rows(cost_matrix)

    print("After row reduction")
    print(cost_matrix)

    # subtract col minima
    reduce_cols(cost_matrix)

    print("After column reduction")
    print(cost_matrix)

    independent_zeros = find_independent_zeros(cost_matrix)
    print("Independent zeros")
    print(independent_zeros)


# testing with random values

utilities = {
    0: [
        ((2.0, 3.0), -5.0),
        ((5.0, 7.0), -8.0),
        ((9.0, 2.0), -3.0),
        ((4.0, 8.0), -6.0)
    ],
    1: [
        ((2.0, 3.0), -4.0),
        ((5.0, 7.0), -2.0),
        ((9.0, 2.0), -7.0),
        ((4.0, 8.0), -5.0)
    ],
    2: [
        ((2.0, 3.0), -6.0),
        ((5.0, 7.0), -3.0),
        ((9.0, 2.0), -5.0),
        ((4.0, 8.0), -2.0)
    ]
}

assign_frontiers_hungarian(utilities=utilities)