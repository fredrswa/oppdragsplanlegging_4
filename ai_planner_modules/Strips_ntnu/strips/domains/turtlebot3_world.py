from strips.operators import Action
from strips.states import State, PartialState, Literal, STRIPSProblem
from misc.utils import arg_info, currentframe
from misc.functions import pairs
from itertools import permutations

class Clear(Literal): pass
class OnTable(Literal): pass
class ArmEmpty(Literal): pass
class Holding(Literal): pass
class On(Literal): pass

# class for Turtlebot3

class At(Literal): pass
class Empty(Literal): pass
class Photo(Literal):pass
class noPhoto(Literal):pass
class Rturn(Literal):pass
class noTurn(Literal):pass



class Pick(Action):
    def __init__(self, obj):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {Clear(obj), OnTable(obj), ArmEmpty()}
        self.effects = {Holding(obj),
                        ~Clear(obj), ~OnTable(obj), ~ArmEmpty()}

class Place(Action):
    def __init__(self, obj):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {Holding(obj)}
        self.effects = {Clear(obj), OnTable(obj), ArmEmpty(),
                        ~Holding(obj)}

class Stack(Action):
    def __init__(self, obj, under_obj):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {Holding(obj), Clear(under_obj)}
        self.effects = {Clear(obj), ArmEmpty(), On(obj, under_obj),
                        ~Holding(obj), ~Clear(under_obj)}

class Unstack(Action):
    def __init__(self, obj, under_obj):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {Clear(obj), ArmEmpty(), On(obj, under_obj)}
        self.effects = {Holding(obj), Clear(under_obj),
                        ~Clear(obj), ~ArmEmpty(), ~On(obj, under_obj)}

class Mover(Action):
    def __init__(self, obj, under_obj):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {Clear(obj), ArmEmpty(), On(obj, under_obj)}
        self.effects = {Holding(obj), Clear(under_obj),
                    ~Clear(obj), ~ArmEmpty(), ~On(obj, under_obj)}

# Here define actions for robots

class Mr12(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}

class Mr21(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}

class Mr23(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}

class Mr32(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}


class Mr34(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}

class Mr43(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}

class Mr45(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}

class Mr54(Action):
    def __init__(self, robot, loc1,loc2):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc1), Empty(loc2)}
        self.effects = {At(robot,loc2), ~Empty(loc2),~At(robot,loc1)}

class taking_photo(Action):
    def __init__(self, robot, loc):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc), noPhoto(robot)}
        self.effects = {Photo(robot), ~noPhoto(robot)}

class making_turn(Action):
    def __init__(self, robot, loc):
        super(self.__class__, self).__init__(arg_info(currentframe()))
        self.conditions = {At(robot,loc), noTurn(robot)}
        self.effects = {Rturn(robot), ~noTurn(robot)}



###########################################################################

# Here define domains and  problem

def line_stack_blocks(n=10, height=5):
    height = max(height, 0)
    n = max(height, n)
    blocks = ['Block{}'.format(i) for i in range(1, n+1)]

    operators = [Pick(item) for item in blocks] + \
        [Place(item) for item in blocks] + \
        [Unstack(*item) for item in permutations(blocks, 2)] + \
        [Stack(*item) for item in permutations(blocks, 2)]

    initial = State({OnTable(block) for block in blocks} |
                    {Clear(block) for block in blocks} |
                    {ArmEmpty()})

    tower = blocks[:height]
    goal = PartialState({OnTable(blocks[0]), ArmEmpty()} |
                        {On(obj, under_obj) for under_obj, obj in pairs(tower)})

    return STRIPSProblem(initial, goal, operators)


# Domain for turtlebot3
def turtlebot3():

    robot = "r"
    location=["l1","l2","l3","l4","l5"]
    operators = [Mr12(robot,location[0],location[1]),taking_photo(robot,location[1]),Mr23(robot,location[1],location[2]),Mr34(robot,location[2],location[3]),
                 Mr45(robot,location[3],location[4]),making_turn(robot,location[2]),
                 Mr21(robot,location[1],location[0]),Mr32(robot,location[2],location[1]),
                 Mr43(robot,location[3],location[2]),Mr54(robot,location[4],location[3])]

    initial = State({At(robot,location[0]),noTurn(robot), Empty(location[1]),noPhoto(robot),Empty(location[2]),Empty(location[3]),Empty(location[4])})

    goal = PartialState({At(robot,location[4]),Photo(robot),Rturn(robot)})

    return STRIPSProblem(initial, goal, operators)


###########################################################################

# Here define problems menu
PROBLEMS = [
    line_stack_blocks,
    turtlebot3
]
