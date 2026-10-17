#include <bits/stdc++.h>
using namespace std;

const int MAXN = 1005;
int n;
char a[MAXN][MAXN];
bool vis[MAXN][MAXN];

int px[MAXN * MAXN];   // 栈里存路径坐标
int py[MAXN * MAXN];
int top = 0;           // 栈顶，同时就是当前路径长度

int dx[4] = {-1, 1, 0, 0};
int dy[4] = {0, 0, -1, 1};

int main()
{
    cin >> n;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            cin >> a[i][j];

    if (a[0][0] == '1' || a[n - 1][n - 1] == '1')
    {
        cout << -1 << "\n";
        return 0;
    }

    px[top] = 0;             // 起点入栈
    py[top] = 0;
    top++;
    vis[0][0] = true;

    while (top > 0)
    {
        int x = px[top - 1], y = py[top - 1];
        if (x == n - 1 && y == n - 1) break;   // 到达终点

        bool moved = false;
        for (int k = 0; k < 4; k++)
        {
            int nx = x + dx[k], ny = y + dy[k];
            if (nx < 0 || nx >= n || ny < 0 || ny >= n) continue;
            if (vis[nx][ny] || a[nx][ny] == '1') continue;

            vis[nx][ny] = true;
            px[top] = nx;    // 入栈
            py[top] = ny;
            top++;
            moved = true;
            break;
        }
        if (!moved) top--;   // 四个方向都不通，出栈回退
    }

    if (top == 0)
    {
        cout << -1 << "\n";
        return 0;
    }

    for (int i = 0; i < top; i++)
    {
        if (i) cout << "->";
        cout << "(" << px[i] + 1 << "," << py[i] + 1 << ")";
    }
    cout << "\n";
    return 0;
}
