// The ELP advertises MJPEG at 30 Hz and uncompressed video at 6 Hz at 1080p.
// Use the device's high-rate format and source timestamps instead of pipe arrival.
#import <AVFoundation/AVFoundation.h>
#import <CoreImage/CoreImage.h>

@interface Sink : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate>
@property(strong) CIContext *context;
@property BOOL metering;
@property double nextSample;
@end

// Camera-only process. Sample the same 180-degree orientation as the wrist JPEG.
static void meter(CVPixelBufferRef pb, double pts) {
    if (CVPixelBufferGetWidth(pb) != 1920 || CVPixelBufferGetHeight(pb) != 1080 ||
        CVPixelBufferGetPixelFormatType(pb) != kCVPixelFormatType_32BGRA ||
        CVPixelBufferLockBaseAddress(pb, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess)
        exit(1);
    uint8_t luma[108][192];
    const uint8_t *base = CVPixelBufferGetBaseAddress(pb);
    size_t stride = CVPixelBufferGetBytesPerRow(pb);
    for (int y = 0; y < 108; ++y) {
        const uint8_t *row = base + (1074 - 10 * y) * stride;
        for (int x = 0; x < 192; ++x) {
            const uint8_t *p = row + 4 * (1914 - 10 * x);
            luma[y][x] = (29 * p[0] + 150 * p[1] + 77 * p[2]) >> 8;
        }
    }
    CVPixelBufferUnlockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
    if (fwrite(&pts, sizeof(pts), 1, stdout) != 1 ||
        fwrite(luma, sizeof(luma), 1, stdout) != 1 || fflush(stdout))
        exit(1);
}

@implementation Sink
- (void)captureOutput:(AVCaptureOutput *)output
    didOutputSampleBuffer:(CMSampleBufferRef)sample
           fromConnection:(AVCaptureConnection *)connection {
    @autoreleasepool {
        double pts = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sample));
        CVPixelBufferRef pb = CMSampleBufferGetImageBuffer(sample);
        if (!pb || !isfinite(pts))
            return;
        if (self.metering) {
            if (pts >= self.nextSample) {
                self.nextSample = pts + .25;
                meter(pb, pts);
            }
            return;
        }
        CIImage *im = [[CIImage imageWithCVPixelBuffer:pb]
            imageByApplyingOrientation:kCGImagePropertyOrientationDown];
        CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        NSData *jpeg = [self.context JPEGRepresentationOfImage:im colorSpace:cs options:@{}];
        CGColorSpaceRelease(cs);
        if (!jpeg.length)
            return;
        uint32_t n = (uint32_t)jpeg.length;
        if (fwrite(&pts, 8, 1, stdout) != 1 || fwrite(&n, 4, 1, stdout) != 1 ||
            fwrite(jpeg.bytes, 1, n, stdout) != n || fflush(stdout))
            exit(1);
    }
}
@end

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc != 1 && (argc != 2 || strcmp(argv[1], "--meter")))
            return 2;
        AVCaptureDevice *cam = nil;
        for (AVCaptureDevice *dev in [AVCaptureDevice devicesWithMediaType:AVMediaTypeVideo]) {
            if ([dev.localizedName isEqualToString:@"HD USB Camera"] &&
                [dev.uniqueID.lowercaseString hasSuffix:@"32e49230"]) {
                if (cam) {
                    fprintf(stderr, "Ambiguous ELP\n");
                    return 1;
                }
                cam = dev;
            }
        }
        if (!cam) {
            fprintf(stderr, "Missing ELP 32e4:9230\n");
            return 1;
        }
        NSError *err = nil;
        AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:cam error:&err];
        if (!input) {
            NSLog(@"ELP: %@", err);
            return 1;
        }
        AVCaptureSession *session = [AVCaptureSession new];
        [session beginConfiguration];
        [session addInput:input];
        AVCaptureVideoDataOutput *output = [AVCaptureVideoDataOutput new];
        output.alwaysDiscardsLateVideoFrames = YES;
        output.videoSettings =
            @{(id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA)};
        Sink *sink = [Sink new];
        sink.metering = argc == 2;
        if (!sink.metering)
            sink.context = [CIContext contextWithOptions:@{kCIContextCacheIntermediates : @NO}];
        [output setSampleBufferDelegate:sink
                                  queue:dispatch_queue_create("wrist", DISPATCH_QUEUE_SERIAL)];
        [session addOutput:output];
        AVCaptureDeviceFormat *target = nil;
        CMTime period = kCMTimeInvalid;
        for (AVCaptureDeviceFormat *fmt in cam.formats) {
            CMVideoDimensions size = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
            for (AVFrameRateRange *speed in fmt.videoSupportedFrameRateRanges) {
                if (size.width == 1920 && size.height == 1080 &&
                    fabs(speed.maxFrameRate - 30) < .1) {
                    target = fmt;
                    period = speed.minFrameDuration;
                }
            }
        }
        if (!target || ![cam lockForConfiguration:&err]) {
            NSLog(@"ELP format unavailable: %@", err);
            return 1;
        }
        cam.activeFormat = target;
        cam.activeVideoMinFrameDuration = period;
        cam.activeVideoMaxFrameDuration = period;
        [cam unlockForConfiguration];
        [session commitConfiguration];
        [session startRunning];
        if (!session.isRunning)
            return 1;
        [[NSRunLoop currentRunLoop] run];
        [session stopRunning];
        [output setSampleBufferDelegate:nil queue:NULL];
        (void)sink.context;
    }
    return 0;
}
