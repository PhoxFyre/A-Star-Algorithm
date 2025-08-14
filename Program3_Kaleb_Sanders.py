import numpy
import math
# Program 3 by Kaleb Sanders
# Implementing an A* Algorithm with Nodes and Connections from 2 files with 5 paths for text file output.

#----------------------------------------------------------------

# Initialize constants used by pathfinding algorithms.

INFINITY  = math.inf
UNDEFINED = 0
UNVISITED = 1
OPEN      = 2
CLOSED    = 3

# Initialize constants used for indexes in graph nodes data structure.
# Constants start at 3 because first two columns loaded from input nodes file are not used by algorithms.

STATUS    =  2  # Status of node; UNVISITED, OPEN, or CLOSED
COSTSOFAR =  3  # Cost of shortest path found so far to this node
HEURISTIC =  4  # Estimated heuristic cost
TOTAL     =  5  # Estimated total cost
PREVIOUS  =  6  # Previous node in path from start to this node
LOCX     =  7  # Location (position) x coordinate
LOCZ     =  8  # Location (position) z coordinate
PLOTNBR  = 9  # Plotting position for node number (1=below, 2=left, 3=above, 4=right)
PLOTPOS  = 10  # Plotting position for node name (1=below, 2=left, 3=above, 4=right)
PLOTNAME = 11  # Node name

# Initialize constants used for indexes in graph connections data structure.
# Constants start at 3 because first two columns loaded from input nodes file are not used by algorithms.

FROMNODE =  2  # Connection from node number
TONODE   =  3  # Connection to node number
COST      =  4  # Connection cost
COSTPOS  =  5  # Estimated total cost
TYPE      =  6  # Previous node in path from start to this node

#Initialize nodes and conns for clarity of which sublist

NODES = 0 # graph[0]
CONNS = 1 # graph[1]
NODENUMBER = 2 # graph[2]
CONNNUMBER = 3 # graph[3]
#----------------------------------------------------------------

# Data load and printout
nodeCount = 0
connCount = 0
nodeDataList = []
connDataList = []

graph = []
with open('CS 330, Pathfinding, Graph AB Nodes v3.txt', 'r') as f:
    for line in f:
        if line.startswith('"N"'):
            nodeData = line.strip().split(',')
            nodeDataSet = [int(nodeData[STATUS]), int(nodeData[COSTSOFAR]), int(nodeData[HEURISTIC]), int(nodeData[TOTAL]), int(nodeData[PREVIOUS]), float(nodeData[LOCX]), float(nodeData[LOCZ])]
            nodeCount = nodeCount + 1
            nodeDataList.append(nodeDataSet)

with open('CS 330, Pathfinding, Graph AB Connections v3.txt', 'r') as f:
    for line in f:
        if line.startswith('"C"'):
            connList = line.strip().split(',')
            connDataSet = [int(connList[FROMNODE]), int(connList[TONODE]), int(connList[COST]), int(connList[COSTPOS]), int(connList[TYPE])]
            connCount = connCount + 1
            connDataList.append(connDataSet)

graph = [nodeDataList, connDataList]

print(graph[NODES][1])

print("Nodes")

print("Connections")


#----------------------------------------------------------------
# Then we set up the A*srt algorithm
# Find shortest path from first node to last node using A* algorithm.
# This implementation uses Node Array A*, described in [Millington, 2019] section 4.3.7 pp. 228-230.

# Find the OPEN node with the lowest total cost.
# If more than one open node has the lowest total cost, the lowest numbered node is returned.

def astarFindLowest(graph, openNodes):
    lowestTotal   = min(graph[NODES][openNodes][TOTAL])                    # Determine lowest total cost of all open nodes
    resultIndexes = numpy.where(graph[NODES][openNodes][TOTAL] == lowestTotal)  # Find indexes of all open nodes with lowest total cost
    result         = openNodes[min(resultIndexes)]                        # Find node number of lowest total cost open node with lowest index
    return(result)

# Calculate heuristic value using standard Euclidean 2D distance.

def astarHeuristic(graph, node1, node2):
    distance = math.sqrt((graph[NODES][node2][LOCX] - graph[NODES][node1][LOCX]) ** 2 +
                   (graph[NODES][node2][LOCZ] - graph[NODES][node1][LOCZ]) ** 2)
    return(distance)
 
# Get all outgoing connections for current.node.

def astarGetConnections(graph, currentNode):
    result = numpy.where(graph[CONNS][FROMNODE] == currentNode)
    return(result)

# Find path from start node (first) to goal node (last) using A*.

def astarFindPath(graph, first, last):

    # Initialize node array.

    for i in range(1, graph[nodeCount]):
        graph[NODES][i][STATUS]    = UNVISITED
        graph[NODES][i][COSTSOFAR] = INFINITY
        graph[NODES][i][PREVIOUS]  = UNDEFINED
  

    # Initialize start node (first) and show initial status, before first iteration. 

    graph[NODES][first][STATUS]    = OPEN
    graph[NODES][first][COSTSOFAR] = 0
    iteration                      = 0
    openNodes                      = first  # List (actually an R vector) of nodes currently OPEN.

    # Main loop; execute once for each node, or until path is found.

    while (len(openNodes) > 0):
        iteration = iteration + 1

        # Select current node; end main loop if path has been found.

        currentNode = astarFindLowest(graph, openNodes)
        if (currentNode == last): 
            break                                                        # Goal node reached, end main loop.
        
        # Get outgoing connections (as indexes into connections array) for current node.

        currentConnections = astarGetConnections(graph, currentNode)

        # Inner loop; execute once for each outgoing connection of current node.

        for connection in currentConnections:
            # toNode is node at other end of connection from current node (which is from node of the connection).
            # toCost is sum of COSTSOFAR, cost from start node to to current node,  plus COST, cost of current connection.
        
            toNode = graph[NODES][connection][TONODE]
            toCost = graph[NODES][currentNode][COSTSOFAR] + graph[NODES][connection][COST]
        
            # If the path to the to node via the current node is lower cost than the previous lowest cost path to the to node,
            # then update the to node's fields to reflect the newly found lower cost path.

        if (toCost < graph[NODES][toNode, COSTSOFAR]):
            graph[NODES][toNode][STATUS]    = OPEN
            graph[NODES][toNode][COSTSOFAR] = toCost
            graph[NODES][toNode][HEURISTIC] = astarHeuristic(graph, toNode, last)
            graph[NODES][toNode][TOTAL]     = graph[NODES][toNode][COSTSOFAR] + graph[NODES][toNode][HEURISTIC]
            graph[NODES][toNode][PREVIOUS]  = currentNode
            openNodes                     = numpy.union1d(openNodes, toNode)
        
        graph[NODES][currentNode][STATUS] = CLOSED                  # Close current node.
        openNodes = numpy.setdiff(openNodes, currentNode)              # Remove current node from open list.

    return(graph)

#----------------------------------------------------------------

# Retrieve path nodes from first to last found by either Dijkstra's algorithm or the A* algorithm.

def retrievePath(graph, first, last):
    path    = []
    current = last

    while ((current != first) & (current != UNDEFINED)):
        path = path.append(current)
        current = graph[NODES][current][PREVIOUS]
    

    if (current == first):
        path = path.append(first)
        #Rewrite
        write.text(trace.file, paste("Path from", first, "to", last, "path = ", paste(path, collapse=" "), "cost = ", graph[NODES][last], [COSTSOFAR]))
    else:
        path = []
        #Rewrite
        write.text(trace.file, paste ("Path from", first, "to", last, "not found"))

    return(path)

#---------------------------------------------------------------

# Sends data to astarFindPath for initial data.

graphOut = astarFindPath(graph, 1, 29)
path     = retrievePath(graphOut, 1, 29)

graphOut = astarFindPath(graph, 1, 38)
path     = retrievePath(graphOut, 1, 38)

graphOut = astarFindPath(graph, 11, 1)
path     = retrievePath(graphOut, 11, 1)

graphOut = astarFindPath(graph, 33, 66)
path     = retrievePath(graphOut, 33, 66)

graphOut = astarFindPath(graph, 58, 43)
path     = retrievePath(graphOut, 58, 43)