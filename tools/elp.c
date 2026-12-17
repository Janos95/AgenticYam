// UVC camera terminal, addressed only to the ELP's USB vendor/product.
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/usb/IOUSBLib.h>
#include <stdio.h>
#include <stdlib.h>

typedef IOUSBDeviceInterface **Device;
static Device find_cam(void) {
    io_iterator_t it;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching(kIOUSBDeviceClassName),
                                     &it))
        exit(1);
    Device found = NULL;
    io_service_t service;
    while ((service = IOIteratorNext(it))) {
        IOCFPlugInInterface **plug = NULL;
        SInt32 score;
        IOReturn rc = IOCreatePlugInInterfaceForService(service, kIOUSBDeviceUserClientTypeID,
                                                        kIOCFPlugInInterfaceID, &plug, &score);
        IOObjectRelease(service);
        if (rc || !plug)
            continue;
        Device d = NULL;
        (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID), (LPVOID *)&d);
        (*plug)->Release(plug);
        if (!d)
            continue;
        UInt16 vid = 0, pid = 0;
        (*d)->GetDeviceVendor(d, &vid);
        (*d)->GetDeviceProduct(d, &pid);
        if (vid == 0x32e4 && pid == 0x9230) {
            if (found) {
                fprintf(stderr, "Multiple ELP cameras\n");
                exit(1);
            }
            found = d;
        } else
            (*d)->Release(d);
    }
    IOObjectRelease(it);
    if (!found) {
        fprintf(stderr, "No ELP camera found\n");
        exit(1);
    }
    return found;
}
static unsigned control(Device d, unsigned req, unsigned selector, unsigned value) {
    IOUSBDevRequest cmd = {.bmRequestType = req == 1 ? 0x21 : 0xa1,
                           .bRequest = req,
                           .wValue = selector << 8,
                           .wIndex = 0x0100,
                           .wLength = selector == 2 ? 1 : 4,
                           .pData = &value};
    IOReturn rc = (*d)->DeviceRequest(d, &cmd);
    if (rc || cmd.wLenDone != cmd.wLength) {
        fprintf(stderr, "UVC request %02x selector %u result 0x%08x (%u bytes)\n", req, selector,
                rc, cmd.wLenDone);
        exit(1);
    }
    return value;
}
int main(int argc, char **argv) {
    Device d = find_cam();
    unsigned lo = control(d, 0x82, 4, 0), hi = control(d, 0x83, 4, 0);
    if (argc == 2 && !strcmp(argv[1], "auto"))
        control(d, 1, 2, 8);
    else if (argc == 2) {
        char *end;
        long value = strtol(argv[1], &end, 10);
        if (*end || value < (long)lo || value > (long)hi)
            return 2;
        if (control(d, 0x81, 2, 0) != 1)
            control(d, 1, 2, 1);
        control(d, 1, 4, (unsigned)value);
    } else if (argc != 1)
        return 2;
    printf("ELP mode %u, exposure %u x 100 us (range %u..%u)\n", control(d, 0x81, 2, 0),
           control(d, 0x81, 4, 0), lo, hi);
    (*d)->Release(d);
}
