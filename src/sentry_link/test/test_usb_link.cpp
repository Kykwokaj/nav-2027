#include "link.hpp"

#include <gtest/gtest.h>

using sentry_link::LinkError;
using sentry_link::UsbLink;

// No device answers to this product ID, so opening fails cleanly whether or not a board is plugged in.
TEST(UsbLink, OpeningAnAbsentBoardFailsWithALinkError)
{
  try {
    UsbLink link(0xC0DE, 0xFFFF, 0x0400);
    FAIL() << "opened a board that does not exist";
  } catch (const LinkError& error) {
    const std::string message = error.what();
    // Without USB access (for example in a sandbox) libusb itself fails to start instead.
    EXPECT_TRUE(message.find("c0de:ffff") != std::string::npos || message.find("libusb") != std::string::npos)
      << message;
  }
}
