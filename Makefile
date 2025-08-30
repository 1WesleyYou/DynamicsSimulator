release:
	ORT_LIB_LOCATION=../onnxruntime-linux-aarch64-glibc2_17-Release-1.20.2/lib/ cargo build --release

debug:
	ORT_LIB_LOCATION=../onnxruntime-linux-aarch64-glibc2_17-Release-1.20.2/lib/ cargo build