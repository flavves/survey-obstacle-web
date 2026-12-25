# Fields2Cover 2.1.0 with its Python bindings, built from the PyPI source release.
FROM ubuntu:22.04@sha256:1aa979d85661c488ce030ac292876cf6ed04535d3a237e49f61542d8e5de5ae0

RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake curl git libboost-dev libeigen3-dev libgdal-dev libgeos-dev \
      libtbb-dev libtinyxml2-dev nlohmann-json3-dev python3-dev python3-pip swig \
 && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL -o /tmp/ortools.tar.gz https://github.com/google/or-tools/releases/download/v9.9/or-tools_amd64_ubuntu-22.04_cpp_v9.9.3963.tar.gz \
 && echo "a611133f4e9b75661c637347ebadff79539807cf8966eb9c176c2c560aad0a84  /tmp/ortools.tar.gz" | sha256sum -c - \
 && mkdir /opt/ortools && tar -xzf /tmp/ortools.tar.gz -C /opt/ortools --strip-components=1 && rm /tmp/ortools.tar.gz

ENV CMAKE_PREFIX_PATH=/opt/ortools LD_LIBRARY_PATH=/opt/ortools/lib CMAKE_BUILD_PARALLEL_LEVEL=8
RUN echo "fields2cover==2.1.0 --hash=sha256:756ed60234dd9b0b1ba19d3cf4f8e1ade18744754bba548c3742b2c30a37e640" > /tmp/requirements.txt \
 && python3 -m pip install --no-cache-dir --no-binary fields2cover -r /tmp/requirements.txt \
 && python3 -c "import fields2cover as f2c; f2c.RP_RoutePlannerBase()"

COPY plan.py /plan.py
ENTRYPOINT ["python3", "/plan.py"]
