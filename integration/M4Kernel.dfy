// Executable kernel for Graph Generation V1.0 adapter.
// Module naming attribute is for Python interop only; no external methods.
module {:extern "M4Core"} M4Core {
  class Kernel {
    // Features have a common positive denominator chosen by the adapter.
    // All nine coefficient numerators use denominator 10^16.
    static function Weighted(a:int,b:int,c:int,d:int,e:int,f:int,g:int,h:int,i:int): int {
      10000000000000000*a + 36800955107383198*b + 4931611874530956*c +
      40311143641306410*d + 51989194613909420*e + 40211143641306410*f +
      33206293149596426*g + 18958495755651545*h + 33429331556028936*i
    }
    static method PriceNumerator(a:int,b:int,c:int,d:int,e:int,f:int,g:int,h:int,i:int) returns (n:int)
      requires 0<=a && 0<=b && 0<=c && 0<=d && 0<=e && 0<=f && 0<=g && 0<=h && 0<=i
      ensures n==Weighted(a,b,c,d,e,f,g,h,i)
      ensures n>=0
    { n:=Weighted(a,b,c,d,e,f,g,h,i); }

    // 0 stale, 1 identical replay, 2 conflict, 3 valid delta, 4 wrong predecessor.
    // The Python adapter compares canonical contents and handles mission scope.
    static method Gate(last:int,incoming:int,parent:int,same:bool) returns (action:int)
      ensures action==0 <==> incoming<last
      ensures action==1 <==> incoming==last && same
      ensures action==2 <==> incoming==last && !same
      ensures action==3 <==> incoming>last && parent==last
      ensures action==4 <==> incoming>last && parent!=last
      ensures 0<=action<=4
    {
      if incoming<last { action:=0; }
      else if incoming==last { if same { action:=1; } else { action:=2; } }
      else if parent==last { action:=3; } else { action:=4; }
    }

    static function Shared(h:real,v:real):real { if h<=1.5*v then h else 1.5*v }
    static function CrawlCost(l:real,a:real,d:real):real {
      (if l>=d then l-d else 0.0)+3.6800955107383198*a+0.4931611874530956*d
    }
    static function AirCost(h:real,a:real,d:real,s:real,t:real,n:real):real {
      4.031114364130641*(h-s)+5.198919461390942*a+4.021114364130641*d+
      3.3429331556028936*s+3.3206293149596426*t+1.8958495755651545*n
    }
    static lemma SharedRange(h:real,v:real)
      requires h>=0.0 && v>=0.0
      ensures 0.0<=Shared(h,v)<=h
      ensures Shared(h,v)<=1.5*v
    {}
    static lemma SharedMonotone(h1:real,h2:real,v:real)
      requires 0.0<=h1<=h2 && v>=0.0
      ensures Shared(h1,v)<=Shared(h2,v)
      ensures h1-Shared(h1,v)<=h2-Shared(h2,v)
    { if h2<=1.5*v { assert h1<=1.5*v; } else if h1<=1.5*v {} }
    static lemma CrawlNonnegative(l:real,a:real,d:real)
      requires l>=0.0 && a>=0.0 && d>=0.0
      ensures CrawlCost(l,a,d)>=0.0
    {}
    static lemma CrawlAggregation(l1:real,l2:real,a1:real,a2:real,d1:real,d2:real)
      requires 0.0<=d1<=l1 && 0.0<=d2<=l2 && a1>=0.0 && a2>=0.0
      ensures CrawlCost(l1+l2,a1+a2,d1+d2)==CrawlCost(l1,a1,d1)+CrawlCost(l2,a2,d2)
    {}
    static lemma AirNonnegative(h:real,a:real,d:real,s:real,t:real,n:real)
      requires 0.0<=s<=h && a>=0.0 && d>=0.0 && t>=0.0 && n>=0.0
      ensures AirCost(h,a,d,s,t,n)>=0.0
    {}
    static lemma AirAggregation(h1:real,h2:real,a1:real,a2:real,d1:real,d2:real,s1:real,s2:real)
      ensures AirCost(h1+h2,a1+a2,d1+d2,s1+s2,0.0,0.0)==
        AirCost(h1,a1,d1,s1,0.0,0.0)+AirCost(h2,a2,d2,s2,0.0,0.0)
    {}
    static lemma FlatCrawlPreferred(l:real)
      requires l>0.0
      ensures CrawlCost(l,0.0,0.0)<AirCost(l,0.0,0.0,0.0,0.0,0.0)
    {}
    static lemma EncloseAir(h1:real,h2:real,a:real,d:real,s1:real,s2:real,t:real,n:real)
      requires s1<=s2 && h1-s1<=h2-s2
      ensures AirCost(h1,a,d,s1,t,n)<=AirCost(h2,a,d,s2,t,n)
    {}
  }
}
