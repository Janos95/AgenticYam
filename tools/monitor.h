#import <Cocoa/Cocoa.h>
// Read-only panel views. Neither the camera nor history viewer controls the robot.
#import <AVFoundation/AVFoundation.h>
#import <QuartzCore/QuartzCore.h>

static NSView *surface(NSView *parent, NSRect rect, CGFloat radius) {
    NSView *v = [[NSView alloc] initWithFrame:rect];
    v.wantsLayer = YES;
    v.layer.cornerRadius = radius;
    v.layer.masksToBounds = YES;
    v.layer.backgroundColor = [NSColor colorWithWhite:.10 alpha:1].CGColor;
    [parent addSubview:v];
    return v;
}

static void startPreview(NSView *view) {
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
      @autoreleasepool {
          AVCaptureDevice *camera = nil;
          for (AVCaptureDevice *dev in [AVCaptureDevice devicesWithMediaType:AVMediaTypeVideo]) {
              if (![dev.localizedName isEqualToString:@"HD USB Camera"] ||
                  ![dev.uniqueID.lowercaseString hasSuffix:@"32e49230"])
                  continue;
              if (camera)
                  return;
              camera = dev;
          }
          if (!camera)
              return;
          AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:camera error:NULL];
          AVCaptureSession *session = [AVCaptureSession new];
          if (!input || ![session canAddInput:input])
              return;
          [session addInput:input];
          if ([session canSetSessionPreset:AVCaptureSessionPreset1920x1080])
              session.sessionPreset = AVCaptureSessionPreset1920x1080;
          dispatch_async(dispatch_get_main_queue(), ^{
            AVCaptureVideoPreviewLayer *preview = [AVCaptureVideoPreviewLayer layerWithSession:session];
            preview.frame = view.bounds;
            preview.videoGravity = AVLayerVideoGravityResizeAspect;
            preview.connection.automaticallyAdjustsVideoMirroring = NO;
            if (preview.connection.isVideoMirroringSupported)
                preview.connection.videoMirrored = NO;
            [preview setAffineTransform:CGAffineTransformMakeRotation(M_PI)];
            [view.layer addSublayer:preview];
            dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
              [session startRunning];
            });
          });
      }
    });
}

@interface Observation : NSButton
@property(strong) NSImage *wide;
@property(strong) NSImage *detail;
@property(strong) NSTextField *caption;
@property(strong) NSImageView *thumb;
@property(strong) NSPanel *viewer;
@end
@implementation Observation
- (BOOL)acceptsFirstMouse:(NSEvent *)event {
    return YES;
}
- (instancetype)initWithFrame:(NSRect)rect {
    if ((self = [super initWithFrame:rect])) {
        self.title = @"";
        self.bordered = NO;
        self.thumb = [[NSImageView alloc]
            initWithFrame:NSMakeRect(0, 22, rect.size.width, rect.size.width * 9 / 16)];
        self.thumb.wantsLayer = YES;
        self.thumb.layer.cornerRadius = 8;
        self.thumb.layer.masksToBounds = YES;
        self.thumb.layer.backgroundColor = [NSColor colorWithWhite:.13 alpha:1].CGColor;
        self.thumb.imageScaling = NSImageScaleProportionallyUpOrDown;
        [self addSubview:self.thumb];
        self.caption = [NSTextField labelWithString:@""];
        self.caption.frame = NSMakeRect(0, 0, rect.size.width, 16);
        self.caption.font = [NSFont monospacedSystemFontOfSize:11 weight:NSFontWeightMedium];
        self.caption.alignment = NSTextAlignmentCenter;
        self.caption.lineBreakMode = NSLineBreakByTruncatingTail;
        self.caption.maximumNumberOfLines = 1;
        [self addSubview:self.caption];
        [self setAccessibilityLabel:@"Observation"];
    }
    return self;
}
- (NSView *)hitTest:(NSPoint)point {
    return [super hitTest:point] ? self : nil;
}
- (void)showImage:(NSImage *)image {
    if (!image)
        return;
    NSRect parent = self.window.frame, screen = self.window.screen.visibleFrame;
    CGFloat left = NSMinX(parent) - NSMinX(screen), right = NSMaxX(screen) - NSMaxX(parent);
    CGFloat width = MIN(700, MAX(left, right) - 20);
    if (width < 100)
        return;
    CGFloat height = MIN(screen.size.height - 12, width * image.size.height / image.size.width);
    CGFloat x = left > right ? NSMinX(parent) - width - 8 : NSMaxX(parent) + 8;
    CGFloat y = MAX(NSMinY(screen) + 4, MIN(NSMaxY(screen) - height - 4, NSMaxY(parent) - height));
    if (!self.viewer) {
        self.viewer = [[NSPanel alloc]
            initWithContentRect:NSMakeRect(x, y, width, height)
                      styleMask:NSWindowStyleMaskBorderless | NSWindowStyleMaskNonactivatingPanel
                        backing:NSBackingStoreBuffered
                          defer:NO];
        self.viewer.ignoresMouseEvents = YES;
        self.viewer.hidesOnDeactivate = NO;
        self.viewer.hasShadow = YES;
        self.viewer.level = NSFloatingWindowLevel;
        self.viewer.backgroundColor = NSColor.clearColor;
        [self.window addChildWindow:self.viewer ordered:NSWindowAbove];
    }
    [self.viewer setFrame:NSMakeRect(x, y, width, height) display:NO];
    NSImageView *photo = [[NSImageView alloc] initWithFrame:NSMakeRect(0, 0, width, height)];
    photo.image = image;
    photo.imageScaling = NSImageScaleProportionallyUpOrDown;
    photo.wantsLayer = YES;
    photo.layer.cornerRadius = 12;
    photo.layer.masksToBounds = YES;
    self.viewer.contentView = photo;
    [self.viewer orderFrontRegardless];
}
- (void)mouseDown:(NSEvent *)event {
    [self showImage:(event.modifierFlags & NSEventModifierFlagOption) ? self.detail : self.wide];
}
- (void)mouseUp:(NSEvent *)event {
    [self.viewer orderOut:nil];
}
- (void)rightMouseDown:(NSEvent *)event {
    [self showImage:self.detail];
}
- (void)rightMouseUp:(NSEvent *)event {
    [self.viewer orderOut:nil];
}
@end

static NSArray *readPhotos(void) {
    NSString *source = [NSString stringWithContentsOfFile:@"source"
                                                 encoding:NSUTF8StringEncoding
                                                    error:NULL];
    if (![source hasPrefix:@"live-"] || [source containsString:@"/"])
        return @[];
    NSString *base = [@".." stringByAppendingPathComponent:source];
    NSString *path = [base stringByAppendingPathComponent:@"history.json"];
    NSData *data = [NSData dataWithContentsOfFile:path];
    static NSData *previous;
    if ([data isEqual:previous])
        return nil;
    previous = data;
    if (!data || data.length > 8192)
        return @[];
    NSArray *entries = [NSJSONSerialization JSONObjectWithData:data options:0 error:NULL];
    if (![entries isKindOfClass:NSArray.class] || entries.count > 3)
        return @[];
    NSMutableArray *result = [NSMutableArray array];
    for (NSDictionary *entry in entries) {
        if (![entry isKindOfClass:NSDictionary.class])
            continue;
        NSString *key = entry[@"id"];
        NSArray *cmd = entry[@"cmd"];
        if (![key isKindOfClass:NSString.class] || key.length != 32 || [key containsString:@"/"] ||
            ![cmd isKindOfClass:NSArray.class] || !cmd.count || cmd.count > 7)
            continue;
        BOOL valid = YES;
        for (id arg in cmd)
            if (![arg isKindOfClass:NSString.class])
                valid = NO;
        if (!valid)
            continue;
        NSString *name = [cmd componentsJoinedByString:@" "];
        if (cmd.count == 7) {
            NSString *xyz = [[cmd subarrayWithRange:NSMakeRange(0, 4)] componentsJoinedByString:@" "];
            NSString *rpy = [[cmd subarrayWithRange:NSMakeRange(4, 3)] componentsJoinedByString:@"° "];
            name = [NSString stringWithFormat:@"%@\n%@°", xyz, rpy];
        }
        NSString *stem = [base stringByAppendingPathComponent:key];
        NSString *state = entry[@"state"];
        BOOL pending = [state isEqual:@"pending"];
        NSImage *wide =
            pending
                ? nil
                : [[NSImage alloc] initWithContentsOfFile:[stem stringByAppendingString:@"-view.jpg"]];
        NSImage *detail =
            pending
                ? nil
                : [[NSImage alloc] initWithContentsOfFile:[stem stringByAppendingString:@"-jaws.jpg"]];
        [result addObject:@{
            @"label" : name,
            @"pending" : @(pending),
            @"rejected" : @([state isEqual:@"rejected"]),
            @"wide" : wide ?: NSNull.null,
            @"detail" : detail ?: NSNull.null
        }];
    }
    return result;
}

static void watchPhotos(NSArray<Observation *> *tiles) {
    dispatch_queue_t queue = dispatch_queue_create("yam.history", DISPATCH_QUEUE_SERIAL);
    static dispatch_source_t timer;
    timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, queue);
    dispatch_source_set_timer(timer, DISPATCH_TIME_NOW, 150 * NSEC_PER_MSEC, 25 * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(timer, ^{
      @autoreleasepool {
          NSArray *rows = readPhotos();
          if (!rows)
              return;
          dispatch_async(dispatch_get_main_queue(), ^{
            for (NSUInteger i = 0; i < tiles.count; i++) {
                Observation *t = tiles[i];
                NSDictionary *r = i < rows.count ? rows[i] : nil;
                t.wide = r[@"wide"] == NSNull.null ? nil : r[@"wide"];
                t.detail = r[@"detail"] == NSNull.null ? nil : r[@"detail"];
                t.thumb.image = t.wide
                                    ?: ([r[@"pending"] boolValue]
                                            ? [NSImage imageWithSystemSymbolName:@"ellipsis"
                                                        accessibilityDescription:@"In progress"]
                                            : nil);
                t.caption.stringValue = r[@"label"] ?: @"";
                BOOL pose = [t.caption.stringValue containsString:@"\n"];
                CGFloat w = t.bounds.size.width;
                t.caption.maximumNumberOfLines = pose ? 2 : 1;
                t.caption.frame = NSMakeRect(0, 0, w, pose ? 29 : 16);
                t.thumb.frame = NSMakeRect(0, pose ? 31 : 22, w, pose ? 60 : w * 9 / 16);
                t.caption.textColor =
                    [r[@"rejected"] boolValue]
                        ? NSColor.systemRedColor
                        : ([r[@"pending"] boolValue] ? NSColor.systemOrangeColor : NSColor.whiteColor);
                t.toolTip = t.caption.stringValue;
            }
          });
      }
    });
    dispatch_resume(timer);
}
