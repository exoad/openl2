// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "testkit.hxx"

#include "openl2_capture.hxx"

#include <cstdio>
#include <fstream>

using namespace openl2;
using testkit::check;

namespace
{
  [[nodiscard]] Str fixturePath()
  {
      const Str here = __FILE__;
      const Size cut = here.find_last_of("\\/");
      return (cut == Str::npos ? Str() : here.substr(0, cut + 1)) + "fixtures/l2_turns.l2cap";
  }

  Void testRealCapture()
  {
      std::printf("-- the capture reader on the real capture --\n");
      const Vec<Vec<UInt8>> want = testkit::datagramsOf(testkit::readFixture("l2_turns.l2cap"));
      CaptureReader reader(fixturePath());
      check(reader.ok(), "the real capture opens");
      Bool same = true;
      Size count = 0;
      Vec<UInt8> datagram;
      CaptureRead status = CaptureRead::CAPTURE_END;
      while((status = reader.next(datagram)) == CaptureRead::CAPTURE_DATAGRAM)
      {
          same = same && count < want.size() && datagram == want[count];
          ++count;
      }
      check(status == CaptureRead::CAPTURE_END, "  and ends at the file's end");
      check(count == want.size() && same, "  every datagram, in order");
      check(reader.next(datagram) == CaptureRead::CAPTURE_END, "  asking again stays at the end");
  }

  Void testRoundTrip()
  {
      std::printf("\n-- writer then reader --\n");
      const Str path = "openl2_capture_roundtrip.l2cap";
      const Vec<Vec<UInt8>> want = {
          { 0x55, 0xAA, 0x05, 0x0A },
          {},
          { 0x00, 0xFF, 0x42 },
      };
      {
          CaptureWriter writer(path);
          check(writer.ok(), "a capture opens for writing");
          Bool wrote = true;
          for(const Vec<UInt8>& datagram : want)
          {
              wrote = writer.write(ByteSpan(datagram)) && wrote;
          }
          check(wrote, "  each datagram, including an empty one");
      }
      {
          CaptureReader reader(path);
          check(reader.ok(), "  and reads back");
          Vec<Vec<UInt8>> got;
          Vec<UInt8> datagram;
          while(reader.next(datagram) == CaptureRead::CAPTURE_DATAGRAM)
          {
              got.push_back(datagram);
          }
          check(got == want, "  the same datagrams in the same order");
      }
      std::remove(path.c_str());
  }

  Void testBadFiles()
  {
      std::printf("\n-- what a capture refuses --\n");
      const Str shortLength = "openl2_capture_short_length.l2cap";
      {
          std::ofstream out(shortLength, std::ios::binary);
          out.write("\x01\x00\x00", 3);
      }
      {
          CaptureReader reader(shortLength);
          Vec<UInt8> datagram;
          check(
              reader.next(datagram) == CaptureRead::CAPTURE_ERROR && !reader.why().empty(),
              "a file ending inside a length is an error with why"
          );
      }
      std::remove(shortLength.c_str());

      const Str shortData = "openl2_capture_short_data.l2cap";
      {
          std::ofstream out(shortData, std::ios::binary);
          Array<UInt8, 4> head = {};
          writeU32(head.data(), 5);
          out.write(reinterpret_cast<const char*>(head.data()), 4);
          out.write("ab", 2);
      }
      {
          CaptureReader reader(shortData);
          Vec<UInt8> datagram;
          check(
              reader.next(datagram) == CaptureRead::CAPTURE_ERROR && !reader.why().empty(),
              "a file ending inside a datagram is an error with why"
          );
      }
      std::remove(shortData.c_str());

      const Str tooLong = "openl2_capture_too_long.l2cap";
      {
          std::ofstream out(tooLong, std::ios::binary);
          Array<UInt8, 4> head = {};
          writeU32(head.data(), static_cast<UInt32>(MAX_DATAGRAM_BYTES + 1));
          out.write(reinterpret_cast<const char*>(head.data()), 4);
      }
      {
          CaptureReader reader(tooLong);
          Vec<UInt8> datagram;
          check(
              reader.next(datagram) == CaptureRead::CAPTURE_ERROR && !reader.why().empty(),
              "a datagram longer than an L2 datagram is refused with why"
          );
      }
      std::remove(tooLong.c_str());

      const Str missing = "openl2_capture_missing.l2cap";
      CaptureReader absent(missing);
      check(!absent.ok() && !absent.why().empty(), "a missing capture says why when opened");
      Vec<UInt8> datagram;
      check(
          absent.next(datagram) == CaptureRead::CAPTURE_ERROR && !absent.why().empty(),
          "  and still says why when read"
      );

      const Str bigPath = "openl2_capture_writer.l2cap";
      {
          CaptureWriter writer(bigPath);
          Vec<UInt8> tooBig(MAX_DATAGRAM_BYTES + 1);
          check(
              !writer.write(ByteSpan(tooBig)) && !writer.why().empty(),
              "the writer refuses a datagram longer than an L2 datagram"
          );
      }
      std::remove(bigPath.c_str());

      const Str noDir = "openl2_capture_no_such_dir/out.l2cap";
      CaptureWriter unwritable(noDir);
      check(!unwritable.ok() && !unwritable.why().empty(), "a writer that cannot open says why");
      check(
          !unwritable.write(ByteSpan()) && !unwritable.why().empty(),
          "  and refuses to write"
      );
  }
}

Int32 main()
{
    testRealCapture();
    testRoundTrip();
    testBadFiles();
    return testkit::finish();
}
