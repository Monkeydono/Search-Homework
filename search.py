import util

class SearchProblem:


    def getStartState(self):

        util.raiseNotDefined()

    def isGoalState(self, state):

        util.raiseNotDefined()

    def getSuccessors(self, state):

        util.raiseNotDefined()

    def getCostOfActions(self, actions):

        util.raiseNotDefined()


def tinyMazeSearch(problem):

    from game import Directions
    s = Directions.SOUTH
    w = Directions.WEST
    return  [s, s, w, s, w, w, s, w]

def depthFirstSearch(problem: SearchProblem):

    fringe = util.Stack()
    start = problem.getStartState()
    fringe.push((start, []))
    visited = set()

    while not fringe.isEmpty():
        state, actions = fringe.pop()
        if state in visited:
            continue
        visited.add(state)

        if problem.isGoalState(state):
            return actions

        for succ, action, _cost in problem.getSuccessors(state):
            if succ not in visited:
                fringe.push((succ, actions + [action]))

    return []

def breadthFirstSearch(problem: SearchProblem):

    fringe = util.Queue()
    start = problem.getStartState()
    fringe.push((start, []))
    visited = {start}

    while not fringe.isEmpty():
        state, actions = fringe.pop()
        if problem.isGoalState(state):
            return actions

        for succ, action, _cost in problem.getSuccessors(state):
            if succ not in visited:
                visited.add(succ)
                fringe.push((succ, actions + [action]))

    return []

def uniformCostSearch(problem: SearchProblem):

    fringe = util.PriorityQueue()
    start = problem.getStartState()
    fringe.push((start, [], 0), 0)
    best_g = {start: 0}

    while not fringe.isEmpty():
        state, actions, g = fringe.pop()

        if g != best_g.get(state, None):
            continue
        if problem.isGoalState(state):
            return actions

        for succ, action, stepCost in problem.getSuccessors(state):
            new_g = g + stepCost
            if succ not in best_g or new_g < best_g[succ]:
                best_g[succ] = new_g
                fringe.push((succ, actions + [action], new_g), new_g)

    return []

def nullHeuristic(state, problem=None):

    return 0

def aStarSearch(problem: SearchProblem, heuristic=nullHeuristic):

    fringe = util.PriorityQueue()
    start = problem.getStartState()
    start_h = heuristic(start, problem)
    fringe.push((start, [], 0), start_h)
    best_g = {start: 0}

    while not fringe.isEmpty():
        state, actions, g = fringe.pop()
        if g != best_g.get(state, None):
            continue
        if problem.isGoalState(state):
            return actions

        for succ, action, stepCost in problem.getSuccessors(state):
            new_g = g + stepCost
            if succ not in best_g or new_g < best_g[succ]:
                best_g[succ] = new_g
                f = new_g + heuristic(succ, problem)
                fringe.push((succ, actions + [action], new_g), f)

    return []


bfs = breadthFirstSearch
dfs = depthFirstSearch
astar = aStarSearch
ucs = uniformCostSearch
