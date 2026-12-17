"""Constants for the Terrance walking environment."""
from etils import epath

ROOT_PATH = epath.Path(__file__).parent
WALK_XML = ROOT_PATH / "xmls" / "terrance_walk.xml"

FEET_SITES = ["l_foot", "r_foot"]
LEFT_FEET_GEOMS = ["l_foot1"]
RIGHT_FEET_GEOMS = ["r_foot1"]
FEET_GEOMS = LEFT_FEET_GEOMS + RIGHT_FEET_GEOMS
FEET_POS_SENSOR = [f"{site}_pos" for site in FEET_SITES]

ROOT_BODY = "pelvis"

GRAVITY_SENSOR = "upvector"
GLOBAL_LINVEL_SENSOR = "global_linvel"
GLOBAL_ANGVEL_SENSOR = "global_angvel"
LOCAL_LINVEL_SENSOR = "local_linvel"
ACCELEROMETER_SENSOR = "accelerometer"
GYRO_SENSOR = "gyro"
