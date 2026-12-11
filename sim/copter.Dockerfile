# ArduPilot SITL (software-in-the-loop) quadcopter, headless.
# The real ArduCopter autopilot code runs against ArduPilot's built-in physics model
# and speaks MAVLink over TCP:
#   5760 = SERIAL0 (primary link: QGroundControl or your ground station)
#   5762 = SERIAL1 (second link: scripts / tests)
#   5763 = SERIAL2 (third link)
FROM ubuntu:22.04

ARG ARDUPILOT_BRANCH=Copter-4.5
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        git ca-certificates build-essential g++ python3 python3-dev python3-pip \
        python3-setuptools pkg-config libtool \
    && rm -rf /var/lib/apt/lists/*

# empy 3.x is required by ArduPilot's MAVLink header generator (empy 4 breaks it)
RUN pip3 install --no-cache-dir "empy==3.3.4" pexpect future pymavlink

WORKDIR /ardupilot
RUN git clone --depth 1 --branch ${ARDUPILOT_BRANCH} --recurse-submodules --shallow-submodules \
        https://github.com/ArduPilot/ardupilot.git . \
    && ./waf configure --board sitl \
    && ./waf copter

EXPOSE 5760 5762 5763

# --model +        : plus-frame quadcopter physics
# --speedup 1      : real time
# -I0              : instance 0 (ports 5760/5762/5763)
# --defaults       : standard SITL copter parameters
# --home           : lat,lon,alt(m),heading  (Melbourne, Albert Park)
CMD ["/ardupilot/build/sitl/bin/arducopter", "--model", "+", "--speedup", "1", "-I0", \
     "--defaults", "/ardupilot/Tools/autotest/default_params/copter.parm", \
     "--home", "-37.8497,144.9680,10,0"]
