.PHONY: all
all: .local/elp .local/wrist .local/scene .local/stop

.local/elp: tools/elp.c
	@mkdir -p .local
	clang -Wall -Wno-deprecated-declarations $< -framework IOKit -framework CoreFoundation -o $@

.local/wrist: tools/wrist.m
	@mkdir -p .local
	clang -O2 -Wall -Wno-deprecated-declarations -fobjc-arc $< -framework Foundation -framework AVFoundation -framework CoreMedia -framework CoreVideo -framework CoreImage -framework CoreGraphics -o $@

.local/scene: tools/scene.m
	@mkdir -p .local
	clang -O2 -Wall -Wno-deprecated-declarations -fobjc-arc $< -framework Foundation -framework AVFoundation -framework CoreMedia -framework CoreVideo -framework CoreImage -framework CoreGraphics -o $@

.local/stop: tools/stop.m tools/monitor.h
	@mkdir -p .local
	clang -O2 -Wall -fobjc-arc -Wno-deprecated-declarations $< -framework Cocoa -framework QuartzCore -framework AVFoundation -framework CoreMedia -o $@
