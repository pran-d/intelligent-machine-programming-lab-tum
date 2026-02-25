from robolink import *  # RoboDK API
from robodk import *    # Robot toolbox
import math
import urllib.request

robolink.import_install('svgpathtools')
import svgpathtools as spt

#-------------------------------------------
# Connect to RoboDK
RDK = robolink.Robolink()
RDK.setSelection([])

# Get the robot
robot = RDK.Item('', robolink.ITEM_TYPE_ROBOT)
tool = robot.getLink(robolink.ITEM_TYPE_TOOL)

# Get the plane (reference frame)
frame = RDK.Item('Board Frame', robolink.ITEM_TYPE_FRAME)

#-------------------------------------------
# Settings
IMAGE_FILE = ""  # Leave this empty ("") to prompt a file explorer

BOARD_WIDTH, BOARD_HEIGHT  = 750, 750  # Size of the image. The image will be scaled keeping its aspect ratio
BOARD_BACKGROUND_COLOR = [0, 0, 0, 1]  # Background of the drawing board (R, G, B, A)

DEFAULT_PATH_COLOR = '#FFFFFF'  # Default drawing colors for path with no styling (should contrast with the background!)
USE_STYLE_COLOR = True
PREFER_STROKE_OVER_FILL_COLOR = True  # Prefer using a path stroke color over a path fill color

TCP_KEEP_TANGENCY = False  # Set to True to keep the tangency along the path
APPROACH = 100.0  # mm, approach distance for each path

MM_X_PIXEL = 1.0  # mm, the path will be cut depending on the pixel size. If this value is changed it is recommended to scale the pixel object.

#-------------------------------------------
# Circle trajectory
radius = 100    # mm
num_points = 50 # number of segments in the circle
height = 0      # z-height above the plane (0 = on plane)

# 2. Decide the centre of the circle relative to the board
x_c = 0.3
y_c = 0.7
#-------------------------------------------
# Get RoboDK Items
RDK = robolink.Robolink()
RDK.setSelection([])

robot = RDK.ItemUserPick(itemtype_or_list=robolink.ITEM_TYPE_ROBOT)
tool = robot.getLink(robolink.ITEM_TYPE_TOOL)
if not robot.Valid() or not tool.Valid():
    quit()

# board_frame = RDK.Item('Board Frame', robolink.ITEM_TYPE_FRAME)

frame = RDK.Item('Board Frame', robolink.ITEM_TYPE_FRAME)
if not frame.Valid():
    quit()

RDK.Render(False)

board_draw = RDK.Item('Drawing Board')  # Drawing boRDK.ItemList(robolink.ITEM_TYPE_FRAME)ard
if board_draw.Valid() and board_draw.Type() == robolink.ITEM_TYPE_OBJECT:
    board_draw.Delete()
board_250mm = RDK.Item('Whiteboard 250mm')
board_250mm.setVisible(False)
board_250mm.Copy()
board_draw = frame.Paste()
board_draw.setVisible(True, False)
board_draw.setName('Drawing Board')
board_draw.Scale([BOARD_WIDTH / 250, BOARD_HEIGHT / 250, 1])  # adjust the board size to the image size (scale)
board_draw.setColor(BOARD_BACKGROUND_COLOR)
RDK.setSelection([])

RDK.Render(True)

#-------------------------------------------
# Initialize the robot
home_joints = transl(-(x_c * BOARD_WIDTH), BOARD_HEIGHT - (y_c * BOARD_HEIGHT), -200)
# robot.JointsHome().tolist()

robot.setPoseFrame(frame)

robot.setPoseTool(tool)
robot.MoveL(home_joints)

# Get target orientation depending on tool orientation at home position
# robot_pose = robomath.transl(BOARD_WIDTH/2, BOARD_HEIGHT/2, 0)
# robot.MoveJ(robot_pose)

#-------------------------------------------
approach_done = False
for i in range(num_points + 1):
    angle = 2 * math.pi * i / num_points
    x = -(x_c * BOARD_WIDTH + radius * math.cos(angle))
    y = BOARD_HEIGHT - (y_c * BOARD_HEIGHT + radius * math.sin(angle))
    z = height

    if not approach_done and i==0:
        # Approach to the first target robomath.rotx(-math.pi)
        target_app = transl(x, y, -APPROACH)
        robot.MoveL(target_app)
        approach_done = True

    target_pose = transl(x, y, z)
    robot.MoveL(target_pose)

# Safe retract from the last target
if approach_done:
    target_app = robomath.transl(x, y, -APPROACH)
    robot.MoveL(target_app)

robot.MoveL(home_joints)
RDK.ShowMessage(f"Done drawing {IMAGE_FILE}!", False)
