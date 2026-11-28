#ifndef IUE_NEUMAIERSUM
#define IUE_NEUMAIERSUM

#include <cmath>

    // https://en.wikipedia.org/wiki/Kahan_summation_algorithm

template<class tReal>
class NeumaierSum final {
private:
  tReal mSum = 0.0;
  tReal mCorr = 0.0;

public:
  NeumaierSum& operator+=(tReal const aNext) {
    tReal const t = mSum + aNext;         // ~ new sum
    if(std::abs(mSum) >= std::abs(aNext)) {
      volatile tReal const u = mSum - t;  // ~ -aNext
      mCorr += u + aNext;                 // ~ 0 
    }
    else {
      volatile tReal const u = aNext - t; // ~ -mSum
      mCorr += u + mSum;                  // ~ 0
    }
    mSum = t;
    return *this;
  }

  operator tReal() const { return mSum + mCorr; }
};

#endif
