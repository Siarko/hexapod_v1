package pl.siarko.sketch.data;

public class TokenManager {
    private static int tokenState = 0;

    public static int getTokenState(){
        return tokenState;
    }

    public static void setTokenState(int state){
        tokenState = state;
    }

    public static boolean isUserNone(){
        return tokenState == -1;
    }
    public static boolean isUserCurrent(){
        return tokenState == 1;
    }
}
