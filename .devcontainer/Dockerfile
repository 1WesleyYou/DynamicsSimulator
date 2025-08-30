FROM balenalib/orangepi-plus2-ubuntu-node:latest

# Install dependencies
RUN apt-get update && \
    apt-get install -y \
    build-essential \
    cmake \
    git \
    libboost-all-dev \
    libeigen3-dev \
    libopencv-dev \
    libpcl-dev \
    can-utils \
    wget \
    unzip \
    python3-pip && \
    rm -rf /var/lib/apt/lists/*

# Install Rust
RUN curl https://sh.rustup.rs -sSf | sh -s -- -y

# Install Node.js dependencies
RUN curl -o- https://raw.githubusercontent.com/nvm-sh/nvm/v0.40.3/install.sh | bash && \
    \. "$HOME/.nvm/nvm.sh" && \
    nvm install 22 && \
    node -v && \
    nvm current && \
    npm -v

RUN wget https://github.com/csukuangfj/onnxruntime-libs/releases/download/v1.20.2/onnxruntime-linux-aarch64-glibc2_17-Release-1.20.2.zip && \
    unzip onnxruntime-linux-aarch64-glibc2_17-Release-1.20.2.zip -d /usr/local/lib && \
    rm onnxruntime-linux-aarch64-glibc2_17-Release-1.20.2.zip

# Set environment variables
ENV LD_LIBRARY_PATH="/usr/local/lib/onnxruntime-linux-aarch64-glibc2_17-Release-1.20.2/lib:${LD_LIBRARY_PATH}"
ENV PATH="/usr/local/lib/onnxruntime-linux-aarch64-glibc2_17-Release-1.20.2/bin:${PATH}"
