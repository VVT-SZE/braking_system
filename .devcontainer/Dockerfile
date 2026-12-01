# Teljes braking_system workspace (C++ node-ok + aeb_perception) EGY
# devcontainerben, saját, friss ROS2 Humble-lel - lásd README.md
# "devcontainer" szekcióját arról, miért váltottunk a sima host-venv-ről
# erre (a host apt-csomagjaival való ütközés, pl. a régi python3-coverage
# vs. numba hiba, ami csak a venv-es próbán jött elő).
FROM ros:humble-ros-base AS dev

ARG USERNAME=vscode
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONUNBUFFERED=1

# Build/colcon eszközök + a Python ML-stack system libjei (ugyanazok, mint
# korábban a venv-es INSTALL.md-ben - open3d/opencv/mmcv ezekre linkel).
# FONTOS: itt MÉG NEM töröljük az apt-listákat (/var/lib/apt/lists) - az
# lentebb a rosdep install (ami maga is apt-get install-t hív) elhasalna
# üres csomaglistával. A törlés a fájl VÉGÉN, egyetlen helyen történik,
# az ÖSSZES apt-függő lépés (ez a blokk + a rosdep install) UTÁN.
RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        -o Acquire::Retries=5 \
        build-essential \
        ca-certificates \
        ffmpeg \
        ninja-build \
        git \
        libgl1 \
        libglib2.0-0 \
        libsm6 \
        libxext6 \
        libxrender1 \
        openssh-client \
        python3-colcon-common-extensions \
        python3-pip \
        python3-rosdep \
        python3-vcstool \
        ros-humble-rmw-cyclonedds-cpp \
        sudo \
        wget

# Defenzíven: ha a bázis image-ben már foglalt az UID/GID 1000 (előfordul
# némelyik Ubuntu-alapú image-nél), ne hasaljon el a build, csak essen
# vissza egy auto-UID-ra - a devcontainer.json "updateRemoteUserUID"-ja
# futásidőben úgyis a host user-éhez igazítja majd.
RUN (groupadd --gid "${USER_GID}" "${USERNAME}" 2>/dev/null || groupadd "${USERNAME}") \
    && (useradd --uid "${USER_UID}" --gid "${USERNAME}" --create-home --shell /bin/bash "${USERNAME}" 2>/dev/null \
        || useradd --gid "${USERNAME}" --create-home --shell /bin/bash "${USERNAME}") \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}"

ENV ROS2_WS=/workspace/ros2_ws
RUN mkdir -p ${ROS2_WS}/src

# ============================================================
# Python ML-stack - EZT SZÁNDÉKOSAN A message-repók lefordítása
# ELŐTT telepítjük: a rosidl_generator_py (amit a lentebbi
# autoware_msgs/tier4_autoware_msgs Python-bindingjai használnak)
# BUILD IDŐBEN numpy fejlécekre (numpy/ndarrayobject.h) szorul - ha ez a
# sorrend megfordulna, a colcon build "fatal error: numpy/ndarrayobject.h:
# No such file or directory"-val hasalna el (ez konkrétan előfordult).
# ============================================================
RUN python3 -m pip install --upgrade pip

# setuptools>=80 kidobta a pkg_resources-t, amit a régebbi csomagok még
# importálnak - ezért pinnelt, régebbi setuptools.
RUN python3 -m pip install "setuptools==69.5.1" wheel

# torch előre, külön (ugyanaz a verzió, mint a requirements.txt-ben).
RUN python3 -m pip install --resume-retries 50 \
    --extra-index-url https://download.pytorch.org/whl/cu121 \
    torch==2.1.0+cu121 torchvision==0.16.0+cu121 triton==2.1.0

# CUDA-s, előre fordított mmcv (forrásból fordítva CPU-only lenne, mert a
# build alatt nincs GPU). A download.openmmlab.com egyes hálózatokról
# nagyon lassú lehet - ilyenkor a GitHub Actions-ös buildet használd.
RUN python3 -m pip install --resume-retries 50 --only-binary mmcv \
    -f https://download.openmmlab.com/mmcv/dist/cu121/torch2.1/index.html "mmcv==2.1.0"

# A requirements.txt innen már csak azt telepíti, ami még nincs meg - a
# torch-ot és a mmcv-t pip "Requirement already satisfied"-ként átugorja.
COPY aeb_perception/requirements.txt /tmp/aeb_perception_requirements.txt
RUN python3 -m pip install --resume-retries 50 -r /tmp/aeb_perception_requirements.txt \
    && rm /tmp/aeb_perception_requirements.txt \
    && python3 -c "import torch, mmcv, mmdet, mmdet3d; from mmcv import ops; assert callable(ops.nms); v = ops.get_compiling_cuda_version(); assert v.startswith('12.'), v; print('ML-stack smoke-teszt OK, mmcv CUDA', v)"

# ============================================================
# A braking_system 3 külön repóból kér message-csomagokat (NEM a
# braking_system repóban vannak, nincs .gitmodules/.repos rájuk - lásd
# README.md "Amit a braking_system forrásából megerősítettem" szekció).
# Ezek stabil, külső függőségek, ezért IDE, image-buildkor bakeoljuk be -
# a braking_system maga NEM ide kerül, azt a devcontainer.json
# bind-mountolja, hogy a host-on szerkesztve azonnal látszódjon.
# ============================================================
WORKDIR ${ROS2_WS}/src

# Verziók rögzítve pontosan a tanári/csapat workspace jelenlegi
# állapotára (2026-11-25), hogy ne egy véletlenül frissebb upstream
# commit-tal próbáljon lefordulni valaki más gépén.
RUN git clone https://github.com/jkk-research/crp_msgs.git \
    && git -C crp_msgs checkout 6e328de \
    && git clone https://github.com/autowarefoundation/autoware_msgs.git \
    && git -C autoware_msgs checkout c0bcee7 \
    && git clone --branch tier4/universe https://github.com/tier4/tier4_autoware_msgs.git \
    && git -C tier4_autoware_msgs checkout c92a340

RUN rosdep init 2>/dev/null || true \
    && rosdep update \
    && . /opt/ros/humble/setup.sh \
    && rosdep install --from-paths . --ignore-src -y --rosdistro humble

# Itt, az ÖSSZES apt-függő lépés (system libek + rosdep install) UTÁN
# töröljük a csomaglistákat egyszer, a végén - lásd a fenti megjegyzést.
RUN apt-get clean \
    && rm -rf /var/lib/apt/lists/*

# A 3 külső message-repo lefordítása MÁR image-buildkor (gyorsítja a
# devcontainer első indítását) - a braking_system a postCreateCommand-ban
# épül rá, colcon incrementálisan csak az új package-eket fordítja. A
# numpy (és a teljes Python ML-stack) ekkorra MÁR telepítve van (lásd
# fentebb), ezért a rosidl_generator_py Python-bindingek buildje nem
# hasal el numpy fejléc hiányában.
RUN . /opt/ros/humble/setup.sh \
    && cd ${ROS2_WS} \
    && colcon build --symlink-install

RUN chown -R "${USERNAME}:${USERNAME}" "${ROS2_WS}"

USER ${USERNAME}
WORKDIR ${ROS2_WS}

# ============================================================
# "release" stage: a feltölthető, önmagában futtatható image - a fenti
# "dev" környezet + a braking_system forrása lefordítva. A devcontainer
# NEM ezt használja (devcontainer.json "target": "dev").
# ============================================================
FROM dev AS release

# Foxglove bridge (élő megjelenítés) és .mcap felvételek lejátszása. Szándékosan
# itt van, nem a "dev" elején, hogy a Python ML-stack build cache-e megmaradjon.
USER root
# Az Ubuntu alap szerverei (archive/security.ubuntu.com) időnként nem érhetők el
# (a GitHub build gépéről sem), ezért innentől az Azure tükörről telepítünk.
ARG UBUNTU_MIRROR=http://azure.archive.ubuntu.com/ubuntu/
RUN sed -i -E "s#http://(archive|security)\.ubuntu\.com/ubuntu/?#${UBUNTU_MIRROR}#g" \
        /etc/apt/sources.list \
    && apt-get update \
    && apt-get install --yes --no-install-recommends \
        -o Acquire::Retries=5 \
        ros-humble-foxglove-bridge \
        ros-humble-rosbag2-storage-mcap \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

COPY --chown=vscode:vscode . ${ROS2_WS}/src/braking_system

RUN apt-get update \
    && . /opt/ros/humble/setup.sh \
    && rosdep update \
    && rosdep install --from-paths ${ROS2_WS}/src --ignore-src -y --rosdistro humble \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

USER vscode
RUN . /opt/ros/humble/setup.sh \
    && colcon build --symlink-install
