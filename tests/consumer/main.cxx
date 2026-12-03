#include <openl2.hxx>

int main()
{
  const openl2::Frame f = openl2::standby();
  return f.size() == openl2::USER_CMD_BYTES ? 0 : 1;
}
