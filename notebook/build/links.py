"""Every source gets a link. linkify() rewrites a page's sources text so each outside source carries its URL.

The replacements run in order; later, shorter ones must not re-match text an earlier one produced,
so each bare address is only replaced where it isn't already part of an https:// link.
"""
import re

REPO = 'https://github.com/advisorylabs/SapphireLib'

# (text as written on the pages, text with its link)
EXACT = [
    ('github.com/LemLib/LemLib and lemlib.readthedocs.io', 'https://github.com/LemLib/LemLib and https://lemlib.readthedocs.io'),
    ('JAR-Template (GitHub)', 'JAR-Template, https://github.com/JacksonAreaRobotics/JAR-Template'),
    # the PiLons site is gone; the team's own forum post hosts the document
    ('thepilons.ca/wp-content/uploads/2018/10/Tracking.pdf', 'https://www.vexforum.com/t/team-5225-introduction-to-position-tracking-document/49640'),
    ('Purdue SIGBots Wiki, Basic Pure Pursuit, wiki.purduesigbots.com', 'Purdue SIGBots Wiki, Basic Pure Pursuit'),
    ('Purdue SIGBots Wiki, Basic Pure Pursuit', 'Purdue SIGBots Wiki, Basic Pure Pursuit, https://wiki.purduesigbots.com/software/control-algorithms/basic-pure-pursuit'),
    ('CMU-RI-TR-92-01 (1992), ri.cmu.edu', 'CMU-RI-TR-92-01 (1992)'),
    ('CMU-RI-TR-92-01 (1992)', 'CMU-RI-TR-92-01 (1992), https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/'),
    ('WPILib docs, Introduction to System Identification and Introduction to DC Motor Feedforward, docs.wpilib.org',
     'WPILib docs, Introduction to System Identification, https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/introduction.html '
     'and Introduction to DC Motor Feedforward, https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-feedforward.html'),
    ('WPILib command-based programming, docs.wpilib.org', 'WPILib command-based programming, https://docs.wpilib.org/en/stable/docs/software/commandbased/index.html'),
    ('WPILib DataLog and AdvantageScope (log replay tools in FRC), docs.wpilib.org',
     'WPILib DataLog, https://docs.wpilib.org/en/stable/docs/software/telemetry/datalog.html and AdvantageScope (log replay in FRC), https://docs.advantagescope.org'),
    ('WPILib robot simulation, docs.wpilib.org', 'WPILib robot simulation, https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/index.html'),
    ('WPILib docs, Trajectory Generation and Following, docs.wpilib.org',
     'WPILib docs, Trajectory Generation and Following, https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/index.html'),
    ('WPILib docs, docs.wpilib.org', 'WPILib docs, https://docs.wpilib.org'),
    ('Probabilistic Robotics (MIT Press, 2005)', 'Probabilistic Robotics (MIT Press, 2005), https://www.probabilistic-robotics.org'),
    ('L. Llamas, "The PID Controller," luisllamas.es', 'L. Llamas, "The PID Controller," https://www.luisllamas.es/en/control-theory-arduino-pid-controller/'),
    ('VEX V5RC 2026-27 Game Manual', 'VEX V5RC 2026-27 Game Manual, https://www.vexrobotics.com/v5/competition/vrc-current-game'),
    ('"Artificial Intelligence for Robotics" (Udacity)', '"Artificial Intelligence for Robotics" (Udacity), https://www.udacity.com/course/artificial-intelligence-for-robotics--cs373'),
    ('S. Thrun (Twiddle)', 'S. Thrun, Udacity CS373 (Twiddle), https://www.udacity.com/course/artificial-intelligence-for-robotics--cs373'),
    ('Automatica 20(5), 1984', 'Automatica 20(5), 1984, https://doi.org/10.1016/0005-1098(84)90014-1'),
    ('Astrom and Hagglund 1984', 'Astrom and Hagglund 1984, https://doi.org/10.1016/0005-1098(84)90014-1'),
    ('Trans. ASME 64, 1942', 'Trans. ASME 64, 1942 (reprinted 1993, https://doi.org/10.1115/1.2899060)'),
    ('Ziegler and Nichols 1942', 'Ziegler and Nichols 1942, https://doi.org/10.1115/1.2899060'),
    ('IEEE ICRA 1999', 'IEEE ICRA 1999, https://doi.org/10.1109/ROBOT.1999.772544'),
    ('Prediction Problems," 1960', 'Prediction Problems," 1960, https://doi.org/10.1115/1.3662552'),
    # we could not find a link to the team's video; their published code is the linkable source
    ('2654E Echo, MCL explanation video (YouTube)', '2654E Echo, Monte Carlo localization for VEX, https://github.com/alexDickhans/echo'),
    ('IEEE Trans. Signal Processing 50(2), 2002', 'IEEE Trans. Signal Processing 50(2), 2002, https://doi.org/10.1109/78.978374'),
    ('Arulampalam et al. 2002', 'Arulampalam et al. 2002, https://doi.org/10.1109/78.978374'),
    ('J. Statistical Software 5(8), 2000, jstatsoft.org', 'J. Statistical Software 5(8), 2000, https://doi.org/10.18637/jss.v005.i08'),
    ('J. SIAM 11(2), 1963', 'J. SIAM 11(2), 1963, https://doi.org/10.1137/0111030'),
    ('Technometrics 16(2), 1974', 'Technometrics 16(2), 1974, https://doi.org/10.1080/00401706.1974.10489171'),
    ('RW-Template (GitHub)', 'RW-Template, https://github.com/2550R/Push_Back'),
    ('IEEE ICRA 2000', 'IEEE ICRA 2000, https://doi.org/10.1109/ROBOT.2000.844766'),
    ('REC Foundation Engineering Notebook Rubric',
     'REC Foundation Guide to Judging (Engineering Notebook Rubric), https://kb.roboticseducation.org/hc/en-us/articles/4788499711127'),
    ('QEMU emulator, qemu.org', 'QEMU emulator, https://www.qemu.org'),
]

# bare addresses that only need https:// put in front
BARE = ['ez-robotics.github.io/EZ-Template', 'pros.cs.purdue.edu/v5', 'okapilib.github.io/OkapiLib',
        'wiki.purduesigbots.com/software/odometry', 'wiki.purduesigbots.com/software/control-algorithms/pid-controller',
        'gm0.org/en/latest/docs/software/tutorials/mecanum-drive.html', 'fbswiki.org', 'docs.lvgl.io/9.2',
        'docs.github.com/actions', 'kb.vex.com', 'prng.di.unimi.it']

# sources inside the team's own notebook or repository: a page reference, or the repository link added below
INTERNAL = ('96671H', 'SapphireLib', 'tests/', 'tools/', 'robot log', 'run by', 'simulator', 'criteria from')

URL = re.compile(r'https://[^\s;,)]+(?:\([^\s;,)]*\)[^\s;,)]*)*')


def linkify(text):
    for old, new in EXACT:
        text = text.replace(old, new)
    for bare in BARE:
        text = re.sub(r'(?<![/\w.])' + re.escape(bare), 'https://' + bare, text)
    text = re.sub(r'(?<![/\w.])vexrobotics\.com/276-', 'https://www.vexrobotics.com/276-', text)
    if 'SapphireLib' in text and REPO not in text:
        text = text.rstrip('.') + '; SapphireLib repository, ' + REPO + '.'
    return text


def unlinked(text):
    """The sources on a page that still have no link and aren't the team's own notebook or code."""
    return [part.strip() for part in text.split('; ')
            if 'https://' not in part and not part.strip().startswith(INTERNAL)]
