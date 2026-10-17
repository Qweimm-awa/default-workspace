#include<bits/stdc++.h>
using namespace std;
const int N = 1005;
int n; char a[N][N]; bool biaoji[N][N];
int px[N * N], py[N * N], top = 0;
int dep = 0;
int dx[4] = {0, 1, 0, -1}, dy[4] = {1, 0, -1, 0};
const char* DIR[4] = {"右", "下", "左", "上"};

void ind() { for (int i = 0; i < dep; i++) cout << "    "; }

bool dfs(int x, int y)
{
    ind(); cout << "-> 进入 (" << x + 1 << "," << y + 1 << ")  [top=" << top << "]\n";
    dep++;
    biaoji[x][y] = 1; px[top] = x; py[top] = y; top++;

    if (x == n - 1 && y == n - 1) {
        dep--; ind(); cout << "   ★ 到终点了, return 1\n";
        return 1;
    }

    for (int k = 0; k < 4; k++) {
        int nx = x + dx[k], ny = y + dy[k];
        if (nx < 0 || nx >= n || ny < 0 || ny >= n) continue;
        if (biaoji[nx][ny] || a[nx][ny] == '1') continue;
        if (dfs(nx, ny)) {
            dep--; ind(); cout << "<- (" << x + 1 << "," << y + 1 << ") 收到 1, return 1\n";
            return 1;
        }
        ind(); cout << "   ↑ 子函数返回了, 控制权回到 (" << x + 1 << "," << y + 1
                    << ") 的 for 循环, 刚才试的是[" << DIR[k] << "], 接着试下一个\n";
    }

    top--;
    dep--;
    ind(); cout << "<- (" << x + 1 << "," << y + 1 << ") 四个方向都不行, top-- 后 return 0\n";
    return 0;
}

int main()
{
    cin >> n;
    for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) cin >> a[i][j];
    if (a[0][0] == '1' || a[n - 1][n - 1] == '1') { cout << -1; return 0; }
    dfs(0, 0);
    cout << "最终路径: ";
    for (int i = 0; i < top; i++) cout << "(" << px[i] + 1 << "," << py[i] + 1 << ")";
    cout << "\n";
}
