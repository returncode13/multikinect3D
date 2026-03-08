FROM python:3.11-slim

# Install system dependencies
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    libusb-1.0-0-dev \
    libglfw3-dev \
    pkg-config \
    libxi-dev \
    libxmu-dev \
    freeglut3-dev \
    && rm -rf /var/lib/apt/lists/*

# Install Python dependencies first (needed for libfreenect build)
RUN pip install --no-cache-dir \
    numpy \
    cython

# Clone and build libfreenect with Python bindings
RUN git clone https://github.com/OpenKinect/libfreenect.git /tmp/libfreenect && \
    cd /tmp/libfreenect && \
    mkdir build && cd build && \
    cmake .. -DBUILD_PYTHON3=ON -DCMAKE_INSTALL_PREFIX=/usr/local && \
    make -j$(nproc) && \
    make install && \
    ldconfig

# Install remaining Python packages
RUN pip install --no-cache-dir \
    opencv-python-headless \
    open3d

WORKDIR /app

COPY . /app

CMD ["python", "pointcloud.py"]
