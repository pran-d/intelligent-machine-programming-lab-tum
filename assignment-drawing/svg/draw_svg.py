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

BOARD_WIDTH, BOARD_HEIGHT  = 750, 750 # Size of the image. The image will be scaled keeping its aspect ratio
DRAWING_WIDTH, DRAWING_HEIGHT = 500, 500
BOARD_BACKGROUND_COLOR = [0, 0, 0, 1]  # Background of the drawing board (R, G, B, A)

DEFAULT_PATH_COLOR = '#FFFFFF'  # Default drawing colors for path with no styling (should contrast with the background!)
USE_STYLE_COLOR = True
PREFER_STROKE_OVER_FILL_COLOR = True  # Prefer using a path stroke color over a path fill color

TCP_KEEP_TANGENCY = False  # Set to True to keep the tangency along the path
APPROACH = 100.0  # mm, approach distance for each path

MM_X_PIXEL = 10.0  # mm, the path will be cut depending on the pixel size. If this value is changed it is recommended to scale the pixel object.
BOARD_COVERAGE = 0.5

#-------------------------------------------
# Load the SVG file
if IMAGE_FILE.startswith('http') and IMAGE_FILE.endswith('.svg'):
    r = urllib.request.urlretrieve(IMAGE_FILE, "drawing.svg")
    IMAGE_FILE = "drawing.svg"

elif not IMAGE_FILE or not os.path.exists(os.path.abspath(IMAGE_FILE)):
    IMAGE_FILE = robodialogs.getOpenFileName(strtitle='Open SVG File', defaultextension='.svg', filetypes=[('SVG files', '.svg')])

if not IMAGE_FILE or not os.path.exists(os.path.abspath(IMAGE_FILE)):
    quit()

paths, path_attribs, svg_attribs = spt.svg2paths2(IMAGE_FILE)

# Scale the SVG to fit in the desired drawing area
# 1. Find the bounding area
xmin, xmax, ymin, ymax = 9e9, 0, 9e9, 0
for path in paths:
    _xmin, _xmax, _ymin, _ymax = path.bbox()
    xmin = min(_xmin, xmin)
    xmax = max(_xmax, xmax)
    ymin = min(_ymin, ymin)
    ymax = max(_ymax, ymax)
bbox_height, bbox_width = ymax - ymin, xmax - xmin


# 2. Scale the SVG file and recenter it to the drawing board
SCALE = min((DRAWING_HEIGHT) / bbox_height, (DRAWING_WIDTH) / bbox_width)/2
svg_height, svg_width = bbox_height * SCALE, bbox_width * SCALE
svg_height_min, svg_width_min = ymin * SCALE, xmin * SCALE
TRANSLATE = complex((DRAWING_WIDTH - svg_width) / 2 - svg_width_min, (DRAWING_HEIGHT - svg_height) / 2 - svg_height_min)
#-------------------------------------------
# Get RoboDK Items
RDK = robolink.Robolink()
RDK.setSelection([])

robot = RDK.ItemUserPick(itemtype_or_list=robolink.ITEM_TYPE_ROBOT)
tool = robot.getLink(robolink.ITEM_TYPE_TOOL)
if not robot.Valid() or not tool.Valid():
    quit()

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
home_joints = transl(-BOARD_WIDTH/2 , BOARD_HEIGHT/2, -200)

robot.setPoseTool(tool)
robot.MoveL(home_joints)

#-------------------------------------------
for path_count, (path, attrib) in enumerate(zip(paths, path_attribs)):
    styles = {}

    approach_done = False
    prev_point = None
    for segment in path.scaled(SCALE).translated(TRANSLATE):
        segment_len = segment.length()
        steps = int(segment_len / MM_X_PIXEL)
        if steps < 1:
            continue

        for i in range(steps + 1):
            t = 1.0
            segment.point(t)
            if i < steps:
                
                i_len = segment_len * i / steps
                t = segment.ilength(i_len)

            point = segment.point(t)
            py, px = point.real, point.imag

            pa = 0
            if prev_point:
                v = point - prev_point
                norm_v = robomath.sqrt(v.real * v.real + v.imag * v.imag)
                v = v / norm_v if norm_v > 1e-6 else complex(1, 0)
                pa = robomath.atan2(v.real, v.imag)

            if not approach_done and i == 0:
                # Safe approach to the first target
                target0 = robomath.transl(-BOARD_WIDTH/2-px-250, BOARD_HEIGHT/2+py-250, 0)
                target0_app = target0 * robomath.transl(0, 0, -APPROACH)
                print(target0_app)
                robot.MoveJ(target0_app)
                approach_done = True
                continue

            
            point_pose = robomath.transl(-BOARD_WIDTH/2+px-250, BOARD_HEIGHT/2+py-250, 0) * robomath.rotz(pa)
            robot_pose = robomath.transl(-BOARD_WIDTH/2+px-250, BOARD_HEIGHT/2+py-250, 0) if not TCP_KEEP_TANGENCY else point_pose
            
            
            robot.MoveL(robot_pose)

            prev_point = point

    # Safe retract from the last target
    if approach_done:
        target_app = robot_pose * robomath.transl(0, 0, -APPROACH)
        robot.MoveL(target_app)

robot.MoveJ(home_joints)
RDK.ShowMessage(f"Done drawing {IMAGE_FILE}!", False)
